"""
Autonomous Mission Controller.

Handles autonomous rescue operations when server connection
is lost or autonomous mode is requested.

Features:
- Grid-based area search
- Local debris detection
- Simplified CV processing on Pi
- Heat signature detection
- Autonomous debris clearing

Author: Rescue Robotics Team
"""

import asyncio
import cv2
import numpy as np
import logging
from typing import Dict, Optional, List, Tuple
from enum import Enum

logger = logging.getLogger('AutonomousController')


class MissionState(Enum):
    """Mission state enumeration."""
    IDLE = 'idle'
    SEARCHING = 'searching'
    DEBRIS_DETECTED = 'debris_detected'
    CLEARING = 'clearing'
    HUMAN_DETECTED = 'human_detected'
    INVESTIGATING = 'investigating'
    RETURNING = 'returning'
    EMERGENCY = 'emergency'


class AutonomousController:
    """
    Autonomous mission controller for rescue operations.

    Implements simplified versions of CV algorithms that can
    run on Raspberry Pi when server connection is unavailable.
    """

    def __init__(self, arduino_manager, camera_manager):
        """
        Initialize autonomous controller.

        Args:
            arduino_manager: Arduino interface manager
            camera_manager: Camera manager
        """
        self.arduino = arduino_manager
        self.camera = camera_manager

        # Mission state
        self.state = MissionState.IDLE
        self.mission_active = False
        self.mission_config: Dict = {}

        # Navigation
        self.grid_position = (0, 0)
        self.search_pattern = 'spiral'
        self.area_covered = set()

        # Detection settings
        self.debris_min_area = 3000
        self.thermal_threshold = 180  # Pixel value for human temp

        # Safety
        self.obstacle_distance_cm = 30
        self.battery_low_threshold = 20

    async def start_autonomous_mission(self, config: Dict):
        """
        Start autonomous rescue mission.

        Args:
            config: Mission configuration
        """
        logger.info("Starting autonomous mission")

        self.mission_config = config
        self.mission_active = True
        self.state = MissionState.SEARCHING

        # Reset navigation
        self.grid_position = (0, 0)
        self.area_covered.clear()

        # Main mission loop
        while self.mission_active:
            try:
                await self._mission_step()
                await asyncio.sleep(0.1)  # Small delay between steps

            except Exception as e:
                logger.error(f"Mission step error: {e}")
                self.state = MissionState.EMERGENCY
                await self._handle_emergency()

    async def stop(self):
        """Stop autonomous mission."""
        logger.info("Stopping autonomous mission")
        self.mission_active = False
        self.state = MissionState.IDLE

        # Stop all movement
        await self.arduino.emergency_stop_all()

    async def _mission_step(self):
        """Execute one step of autonomous mission."""
        if self.state == MissionState.SEARCHING:
            await self._search_step()

        elif self.state == MissionState.DEBRIS_DETECTED:
            await self._handle_debris()

        elif self.state == MissionState.CLEARING:
            await self._clear_debris()

        elif self.state == MissionState.HUMAN_DETECTED:
            await self._handle_human_detected()

        elif self.state == MissionState.INVESTIGATING:
            await self._investigate_area()

        elif self.state == MissionState.RETURNING:
            await self._return_home()

        elif self.state == MissionState.EMERGENCY:
            await self._handle_emergency()

    async def _search_step(self):
        """Execute search pattern step."""
        # Capture frame
        frame = await self.camera.capture_main()

        if frame is None:
            return

        # Check for obstacles
        if await self._check_obstacles(frame):
            await self._avoid_obstacle()
            return

        # Detect debris
        debris = self._detect_debris_simple(frame)

        if debris:
            logger.info(f"Debris detected: {len(debris)} objects")
            self.state = MissionState.DEBRIS_DETECTED
            return

        # Check thermal if endoscope deployed
        thermal_frame = await self.camera.capture_thermal()
        if thermal_frame is not None:
            heat_detected = self._detect_heat_simple(thermal_frame)
            if heat_detected:
                logger.warning("HEAT SIGNATURE DETECTED!")
                self.state = MissionState.HUMAN_DETECTED
                return

        # Move to next search position
        await self._move_search_pattern()

    def _detect_debris_simple(self, frame: np.ndarray) -> List[Dict]:
        """
        Simplified debris detection for on-Pi processing.

        Uses basic CV techniques that can run efficiently on Pi.
        """
        # Convert to grayscale
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

        # Apply Gaussian blur
        blurred = cv2.GaussianBlur(gray, (5, 5), 0)

        # Edge detection
        edges = cv2.Canny(blurred, 50, 150)

        # Dilate to connect edges
        kernel = np.ones((5, 5), np.uint8)
        dilated = cv2.dilate(edges, kernel, iterations=2)

        # Find contours
        contours, _ = cv2.findContours(
            dilated, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
        )

        debris_objects = []

        for contour in contours:
            area = cv2.contourArea(contour)

            if area < self.debris_min_area:
                continue

            # Get bounding rectangle
            x, y, w, h = cv2.boundingRect(contour)

            # Calculate center
            center_x = x + w // 2
            center_y = y + h // 2

            debris_objects.append({
                'center': (center_x, center_y),
                'bounds': (x, y, w, h),
                'area': area,
            })

        return debris_objects

    def _detect_heat_simple(self, thermal_frame: np.ndarray) -> bool:
        """
        Simplified heat detection for human body temperature.

        Args:
            thermal_frame: Thermal camera image

        Returns:
            True if potential human heat signature detected
        """
        # Convert to grayscale if needed
        if len(thermal_frame.shape) == 3:
            gray = cv2.cvtColor(thermal_frame, cv2.COLOR_BGR2GRAY)
        else:
            gray = thermal_frame

        # Threshold for human body temperature range
        _, binary = cv2.threshold(gray, self.thermal_threshold, 255, cv2.THRESH_BINARY)

        # Find hot regions
        contours, _ = cv2.findContours(
            binary, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
        )

        for contour in contours:
            area = cv2.contourArea(contour)

            # Human-sized heat signature
            if 1000 < area < 50000:
                return True

        return False

    async def _check_obstacles(self, frame: np.ndarray) -> bool:
        """
        Check for obstacles in path using simple distance estimation.

        Args:
            frame: Camera frame

        Returns:
            True if obstacle detected
        """
        # Simple obstacle detection using color and edge density
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

        # Check bottom portion of frame (immediate path)
        h, w = gray.shape
        bottom_region = gray[int(h * 0.7):, :]

        # Calculate edge density
        edges = cv2.Canny(bottom_region, 50, 150)
        edge_density = np.sum(edges > 0) / edges.size

        # High edge density = close obstacle
        return edge_density > 0.3

    async def _avoid_obstacle(self):
        """Execute obstacle avoidance maneuver."""
        logger.info("Avoiding obstacle")

        # Stop
        await self.arduino.send_command('tank', 'STOP')
        await asyncio.sleep(0.5)

        # Turn right and try again
        await self.arduino.send_command('tank', 'MOVE:rotate_cw:100:500')
        await asyncio.sleep(0.7)

    async def _handle_debris(self):
        """Handle detected debris."""
        logger.info("Handling debris")

        # Stop movement
        await self.arduino.send_command('tank', 'STOP')

        # Capture frame for debris targeting
        frame = await self.camera.capture_main()

        if frame is None:
            self.state = MissionState.SEARCHING
            return

        debris = self._detect_debris_simple(frame)

        if not debris:
            self.state = MissionState.SEARCHING
            return

        # Target the largest debris
        target = max(debris, key=lambda d: d['area'])

        # Check if graspable (based on size and position)
        if target['area'] < 50000:  # Not too big
            self.state = MissionState.CLEARING
            self._current_target = target
        else:
            # Too big, try to go around
            await self._avoid_obstacle()
            self.state = MissionState.SEARCHING

    async def _clear_debris(self):
        """Clear debris using robotic arm."""
        logger.info("Clearing debris")

        if not hasattr(self, '_current_target'):
            self.state = MissionState.SEARCHING
            return

        target = self._current_target

        # Calculate arm position from target center
        cx, cy = target['center']

        # Simple position mapping (screen coords to arm coords)
        # This is approximate - server CV would do better
        arm_x = (cx - 320) * 0.5  # Map to arm reach
        arm_y = (cy - 240) * 0.5 + 200  # Offset for arm position

        # Send grab command
        grab_cmd = f"GRAB:{int(arm_x)},{int(arm_y)},400:medium"
        await self.arduino.send_command('arm', grab_cmd)

        await asyncio.sleep(3)  # Wait for grab sequence

        # Move to drop position
        await self.arduino.send_command('arm', 'MOVE:0,90,90,90,180')
        await asyncio.sleep(2)

        # Release
        await self.arduino.send_command('arm', 'RELEASE')
        await asyncio.sleep(1)

        # Return arm to home
        await self.arduino.send_command('arm', 'HOME')

        # Continue searching
        self.state = MissionState.SEARCHING

    async def _handle_human_detected(self):
        """Handle potential human detection."""
        logger.warning("HUMAN DETECTED - Initiating investigation")

        # Stop all movement
        await self.arduino.send_command('tank', 'STOP')

        # Deploy endoscope for closer look
        await self.arduino.send_command('endoscope', 'DEPLOY:30:0')
        await asyncio.sleep(2)

        self.state = MissionState.INVESTIGATING

    async def _investigate_area(self):
        """Investigate area with potential human."""
        logger.info("Investigating area")

        # Capture thermal image
        thermal_frame = await self.camera.capture_thermal()

        if thermal_frame is None:
            logger.warning("Thermal camera unavailable")
            self.state = MissionState.SEARCHING
            return

        # Detailed thermal analysis
        heat_detected = self._detect_heat_simple(thermal_frame)

        if heat_detected:
            # Confirmed heat signature - alert and mark location
            logger.critical("CONFIRMED HEAT SIGNATURE - POSSIBLE SURVIVOR")
            await self._mark_survivor_location()

            # Stay in place and retract endoscope
            await self.arduino.send_command('endoscope', 'RETRACT')

            # Enter waiting mode (would normally signal rescue team)
            self.state = MissionState.IDLE
        else:
            # False positive, continue searching
            await self.arduino.send_command('endoscope', 'RETRACT')
            await asyncio.sleep(2)
            self.state = MissionState.SEARCHING

    async def _mark_survivor_location(self):
        """Mark current location as potential survivor site."""
        logger.critical(f"SURVIVOR LOCATION MARKED: Grid {self.grid_position}")

        # In full implementation, would:
        # - Record GPS coordinates
        # - Send alert if connection available
        # - Activate beacon/signal

    async def _move_search_pattern(self):
        """Move to next position in search pattern."""
        # Simple spiral pattern
        x, y = self.grid_position

        # Mark current position as covered
        self.area_covered.add((x, y))

        # Calculate next position (spiral out)
        if self.search_pattern == 'spiral':
            next_pos = self._next_spiral_position(x, y)
        else:
            next_pos = self._next_grid_position(x, y)

        # Move to next position
        dx = next_pos[0] - x
        dy = next_pos[1] - y

        if dx > 0:
            await self.arduino.send_command('tank', 'MOVE:forward:100:1000')
        elif dx < 0:
            await self.arduino.send_command('tank', 'MOVE:backward:100:1000')

        if dy > 0:
            await self.arduino.send_command('tank', 'MOVE:right:100:500')
        elif dy < 0:
            await self.arduino.send_command('tank', 'MOVE:left:100:500')

        await asyncio.sleep(1.5)

        self.grid_position = next_pos

    def _next_spiral_position(self, x: int, y: int) -> Tuple[int, int]:
        """Calculate next position in spiral pattern."""
        # Simple outward spiral
        directions = [(1, 0), (0, 1), (-1, 0), (0, -1)]
        step = max(abs(x), abs(y)) + 1

        for dx, dy in directions:
            next_x, next_y = x + dx, y + dy
            if (next_x, next_y) not in self.area_covered:
                return (next_x, next_y)

        # All adjacent covered, expand spiral
        return (x + 1, y)

    def _next_grid_position(self, x: int, y: int) -> Tuple[int, int]:
        """Calculate next position in grid pattern."""
        # Simple row-by-row
        return (x + 1, y) if x < 5 else (0, y + 1)

    async def _return_home(self):
        """Return to starting position."""
        logger.info("Returning to home position")

        # Simple return - move back to (0, 0)
        x, y = self.grid_position

        while x > 0:
            await self.arduino.send_command('tank', 'MOVE:backward:100:1000')
            await asyncio.sleep(1.5)
            x -= 1

        while y > 0:
            await self.arduino.send_command('tank', 'MOVE:left:100:500')
            await asyncio.sleep(1)
            y -= 1

        self.grid_position = (0, 0)
        self.state = MissionState.IDLE

    async def _handle_emergency(self):
        """Handle emergency situation."""
        logger.error("EMERGENCY STATE")

        # Stop everything
        await self.arduino.emergency_stop_all()

        # Wait before retry
        await asyncio.sleep(5)

        # Try to recover
        self.state = MissionState.IDLE
