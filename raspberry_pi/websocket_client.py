"""
WebSocket Client for Server Communication.

Handles real-time bidirectional communication between
Raspberry Pi and the Django server.

Author: Rescue Robotics Team
"""

import asyncio
import json
import websockets
import logging
import base64
from typing import Optional, Dict, AsyncGenerator
import numpy as np
import cv2

logger = logging.getLogger('WebSocketClient')


class ServerConnection:
    """
    WebSocket connection manager for server communication.

    Handles:
    - Connection establishment and reconnection
    - Command reception and response sending
    - Video frame streaming
    - Status reporting
    """

    def __init__(self, server_url: str):
        """
        Initialize server connection.

        Args:
            server_url: WebSocket URL for robot control endpoint
        """
        self.server_url = server_url
        self.websocket: Optional[websockets.WebSocketClientProtocol] = None
        self.connected = False

        # Connection settings
        self.reconnect_delay = 5  # seconds
        self.ping_interval = 20  # seconds
        self.ping_timeout = 10  # seconds

    async def connect(self) -> bool:
        """
        Connect to server WebSocket.

        Returns:
            True if connected successfully
        """
        try:
            self.websocket = await websockets.connect(
                self.server_url,
                ping_interval=self.ping_interval,
                ping_timeout=self.ping_timeout,
            )

            self.connected = True
            logger.info(f"Connected to server: {self.server_url}")

            # Send initial handshake
            await self.websocket.send(json.dumps({
                'type': 'handshake',
                'client': 'raspberry_pi',
                'version': '1.0.0',
            }))

            return True

        except Exception as e:
            logger.error(f"Connection failed: {e}")
            self.connected = False
            return False

    async def disconnect(self):
        """Disconnect from server."""
        if self.websocket:
            try:
                await self.websocket.close()
            except:
                pass

        self.connected = False
        logger.info("Disconnected from server")

    async def receive_messages(self) -> AsyncGenerator[Dict, None]:
        """
        Async generator for receiving messages from server.

        Yields:
            Parsed message dictionaries
        """
        if not self.websocket:
            return

        try:
            async for message in self.websocket:
                try:
                    data = json.loads(message)
                    yield data
                except json.JSONDecodeError:
                    logger.warning(f"Invalid JSON received: {message}")

        except websockets.ConnectionClosed:
            logger.warning("Connection closed by server")
            self.connected = False

        except Exception as e:
            logger.error(f"Receive error: {e}")
            self.connected = False

    async def send(self, data: Dict) -> bool:
        """
        Send data to server.

        Args:
            data: Dictionary to send as JSON

        Returns:
            True if sent successfully
        """
        if not self.websocket or not self.connected:
            return False

        try:
            await self.websocket.send(json.dumps(data))
            return True

        except Exception as e:
            logger.error(f"Send error: {e}")
            self.connected = False
            return False

    async def send_video_frame(
        self,
        frame: np.ndarray,
        camera: str = 'main',
        quality: int = 70
    ) -> bool:
        """
        Send video frame to server for CV processing.

        Args:
            frame: BGR image
            camera: Camera identifier
            quality: JPEG compression quality

        Returns:
            True if sent successfully
        """
        if not self.connected:
            return False

        try:
            # Encode frame
            encode_params = [cv2.IMWRITE_JPEG_QUALITY, quality]
            _, encoded = cv2.imencode('.jpg', frame, encode_params)
            base64_frame = base64.b64encode(encoded.tobytes()).decode('utf-8')

            # Send frame
            await self.send({
                'type': 'video_frame',
                'camera': camera,
                'frame': base64_frame,
                'width': frame.shape[1],
                'height': frame.shape[0],
            })

            return True

        except Exception as e:
            logger.error(f"Video frame send error: {e}")
            return False

    async def send_thermal_frame(
        self,
        thermal_frame: np.ndarray,
        quality: int = 80
    ) -> bool:
        """
        Send thermal frame to server.

        Args:
            thermal_frame: Thermal image
            quality: Compression quality

        Returns:
            True if sent successfully
        """
        if not self.connected:
            return False

        try:
            encode_params = [cv2.IMWRITE_JPEG_QUALITY, quality]
            _, encoded = cv2.imencode('.jpg', thermal_frame, encode_params)
            base64_frame = base64.b64encode(encoded.tobytes()).decode('utf-8')

            await self.send({
                'type': 'thermal_frame',
                'frame': base64_frame,
            })

            return True

        except Exception as e:
            logger.error(f"Thermal frame send error: {e}")
            return False

    async def send_status(self, status: Dict) -> bool:
        """
        Send robot status to server.

        Args:
            status: Status dictionary

        Returns:
            True if sent successfully
        """
        return await self.send({
            'type': 'status_update',
            'status': status,
        })

    async def request_cv_analysis(
        self,
        frame: np.ndarray,
        analysis_type: str = 'debris'
    ) -> Optional[Dict]:
        """
        Send frame for CV analysis and wait for result.

        Args:
            frame: Image for analysis
            analysis_type: Type of analysis (debris, thermal, obstacle)

        Returns:
            Analysis results or None
        """
        if not self.connected:
            return None

        try:
            # Encode and send
            encode_params = [cv2.IMWRITE_JPEG_QUALITY, 85]
            _, encoded = cv2.imencode('.jpg', frame, encode_params)
            base64_frame = base64.b64encode(encoded.tobytes()).decode('utf-8')

            await self.send({
                'type': 'cv_analysis_request',
                'analysis_type': analysis_type,
                'frame': base64_frame,
            })

            # Wait for response (with timeout)
            try:
                response = await asyncio.wait_for(
                    self.websocket.recv(),
                    timeout=5.0
                )
                return json.loads(response)

            except asyncio.TimeoutError:
                logger.warning("CV analysis request timed out")
                return None

        except Exception as e:
            logger.error(f"CV analysis request error: {e}")
            return None


class VideoStreamClient:
    """
    Dedicated client for video streaming.

    Separates video streaming from control channel for
    better performance.
    """

    def __init__(self, stream_url: str):
        """Initialize video stream client."""
        self.stream_url = stream_url
        self.websocket: Optional[websockets.WebSocketClientProtocol] = None
        self.streaming = False

    async def start_streaming(self):
        """Start video streaming connection."""
        try:
            self.websocket = await websockets.connect(self.stream_url)
            self.streaming = True
            logger.info("Video streaming started")

        except Exception as e:
            logger.error(f"Video stream connection failed: {e}")
            self.streaming = False

    async def stop_streaming(self):
        """Stop video streaming."""
        if self.websocket:
            try:
                await self.websocket.close()
            except:
                pass

        self.streaming = False
        logger.info("Video streaming stopped")

    async def send_frame(self, frame: np.ndarray, quality: int = 70) -> bool:
        """Send video frame."""
        if not self.streaming or not self.websocket:
            return False

        try:
            encode_params = [cv2.IMWRITE_JPEG_QUALITY, quality]
            _, encoded = cv2.imencode('.jpg', frame, encode_params)

            await self.websocket.send(encoded.tobytes())
            return True

        except Exception as e:
            logger.error(f"Frame send error: {e}")
            return False
