"""
Camera Manager for Rescue Robot.

Manages multiple camera sources:
1. Main camera - Forward-facing for navigation and debris detection
2. Endoscope camera - Inside debris for close inspection
3. Thermal camera - For human heat signature detection

Author: Rescue Robotics Team
"""

import asyncio
import cv2
import numpy as np
import logging
import base64
from typing import Optional, Dict
from dataclasses import dataclass

logger = logging.getLogger('CameraManager')


@dataclass
class CameraConfig:
    """Configuration for a camera."""
    name: str
    index: int
    width: int = 640
    height: int = 480
    fps: int = 30
    enabled: bool = True


class CameraManager:
    """
    Manager for robot camera systems.

    Handles initialization, capture, and streaming for
    main, endoscope, and thermal cameras.
    """

    def __init__(self):
        """Initialize camera manager."""
        # Camera configurations
        self.cameras: Dict[str, CameraConfig] = {
            'main': CameraConfig(name='main', index=0),
            'endoscope': CameraConfig(name='endoscope', index=1, enabled=False),
            'thermal': CameraConfig(name='thermal', index=2, enabled=False),
        }

        # OpenCV capture objects
        self.captures: Dict[str, cv2.VideoCapture] = {}

        # State
        self.initialized = False

    async def initialize(self):
        """Initialize all enabled cameras."""
        logger.info("Initializing cameras...")

        for name, config in self.cameras.items():
            if config.enabled:
                await self._init_camera(config)

        self.initialized = True
        logger.info("Camera initialization complete")

    async def _init_camera(self, config: CameraConfig) -> bool:
        """
        Initialize a single camera.

        Args:
            config: Camera configuration

        Returns:
            True if initialized successfully
        """
        try:
            cap = cv2.VideoCapture(config.index)

            if not cap.isOpened():
                logger.warning(f"Camera {config.name} (index {config.index}) not available")
                return False

            # Set resolution and FPS
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, config.width)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, config.height)
            cap.set(cv2.CAP_PROP_FPS, config.fps)

            # Verify settings
            actual_width = cap.get(cv2.CAP_PROP_FRAME_WIDTH)
            actual_height = cap.get(cv2.CAP_PROP_FRAME_HEIGHT)

            self.captures[config.name] = cap
            logger.info(
                f"Initialized {config.name} camera: "
                f"{int(actual_width)}x{int(actual_height)}"
            )
            return True

        except Exception as e:
            logger.error(f"Failed to initialize {config.name} camera: {e}")
            return False

    async def shutdown(self):
        """Release all camera resources."""
        for name, cap in self.captures.items():
            try:
                cap.release()
            except:
                pass

        self.captures.clear()
        self.initialized = False
        logger.info("Cameras released")

    async def capture_main(self) -> Optional[np.ndarray]:
        """
        Capture frame from main camera.

        Returns:
            BGR image or None if capture fails
        """
        return await self._capture('main')

    async def capture_endoscope(self) -> Optional[np.ndarray]:
        """
        Capture frame from endoscope camera.

        Returns:
            BGR image or None if capture fails
        """
        return await self._capture('endoscope')

    async def capture_thermal(self) -> Optional[np.ndarray]:
        """
        Capture frame from thermal camera.

        Returns:
            Thermal image or None if capture fails
        """
        return await self._capture('thermal')

    async def _capture(self, camera_name: str) -> Optional[np.ndarray]:
        """
        Capture frame from specified camera.

        Args:
            camera_name: Name of camera to capture from

        Returns:
            Image or None
        """
        cap = self.captures.get(camera_name)

        if cap is None or not cap.isOpened():
            return None

        try:
            ret, frame = cap.read()
            if ret:
                return frame
            else:
                logger.warning(f"Failed to read from {camera_name} camera")
                return None

        except Exception as e:
            logger.error(f"Capture error from {camera_name}: {e}")
            return None

    def enable_endoscope_cameras(self, enable: bool = True):
        """
        Enable/disable endoscope and thermal cameras.

        Called when endoscope is deployed/retracted.
        """
        self.cameras['endoscope'].enabled = enable
        self.cameras['thermal'].enabled = enable

        if enable:
            # Initialize endoscope cameras
            asyncio.create_task(self._init_camera(self.cameras['endoscope']))
            asyncio.create_task(self._init_camera(self.cameras['thermal']))
        else:
            # Release endoscope cameras
            for name in ['endoscope', 'thermal']:
                if name in self.captures:
                    self.captures[name].release()
                    del self.captures[name]

    def get_status(self) -> Dict:
        """Get status of all cameras."""
        status = {}

        for name, config in self.cameras.items():
            cap = self.captures.get(name)
            status[name] = {
                'configured': config.enabled,
                'active': cap is not None and cap.isOpened(),
                'resolution': f"{config.width}x{config.height}",
                'fps': config.fps,
            }

        return status

    def encode_frame_base64(self, frame: np.ndarray, quality: int = 80) -> str:
        """
        Encode frame as base64 JPEG for transmission.

        Args:
            frame: BGR image
            quality: JPEG quality (0-100)

        Returns:
            Base64 encoded string
        """
        encode_params = [cv2.IMWRITE_JPEG_QUALITY, quality]
        _, encoded = cv2.imencode('.jpg', frame, encode_params)
        return base64.b64encode(encoded.tobytes()).decode('utf-8')

    async def get_encoded_frame(
        self,
        camera_name: str,
        quality: int = 80
    ) -> Optional[str]:
        """
        Capture and encode frame in one operation.

        Args:
            camera_name: Camera to capture from
            quality: JPEG quality

        Returns:
            Base64 encoded frame or None
        """
        frame = await self._capture(camera_name)
        if frame is not None:
            return self.encode_frame_base64(frame, quality)
        return None


class ThermalProcessor:
    """
    Processor for thermal camera data.

    Handles thermal image normalization and colorization.
    """

    def __init__(self):
        """Initialize thermal processor."""
        # Temperature range mapping (adjust based on camera specs)
        self.min_temp = 10.0  # Celsius
        self.max_temp = 50.0

    def normalize_thermal(self, raw_thermal: np.ndarray) -> np.ndarray:
        """
        Normalize thermal data to 0-255 range.

        Args:
            raw_thermal: Raw thermal camera data

        Returns:
            Normalized 8-bit image
        """
        # Assuming 16-bit thermal data
        if raw_thermal.dtype == np.uint16:
            # Normalize to 8-bit
            normalized = ((raw_thermal - raw_thermal.min()) /
                         (raw_thermal.max() - raw_thermal.min()) * 255)
            return normalized.astype(np.uint8)

        return raw_thermal

    def colorize_thermal(self, thermal_gray: np.ndarray) -> np.ndarray:
        """
        Apply color map to thermal image for visualization.

        Args:
            thermal_gray: Grayscale thermal image

        Returns:
            Colorized thermal image (BGR)
        """
        return cv2.applyColorMap(thermal_gray, cv2.COLORMAP_JET)

    def estimate_temperature(self, pixel_value: int) -> float:
        """
        Estimate temperature from pixel value.

        Args:
            pixel_value: 8-bit pixel value

        Returns:
            Estimated temperature in Celsius
        """
        temp_range = self.max_temp - self.min_temp
        return self.min_temp + (pixel_value / 255.0) * temp_range
