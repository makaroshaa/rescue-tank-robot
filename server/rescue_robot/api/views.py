"""
API Views for Rescue Tank Robot Control System.

Provides REST endpoints for:
- Robot status monitoring
- Computer vision processing
- Robotic arm control (5-DOF)
- Tank movement control
- Endoscope deployment and thermal scanning
- Autonomous mission control
"""

import base64
import numpy as np
from rest_framework.views import APIView
from rest_framework.response import Response
from rest_framework import status

from rescue_robot.cv_engine.debris_detector import DebrisDetector
from rescue_robot.cv_engine.thermal.thermal_analyzer import ThermalAnalyzer
from rescue_robot.cv_engine.algorithms.edge_detection import AdvancedEdgeDetector
from rescue_robot.cv_engine.algorithms.contour_analysis import ContourAnalyzer
from rescue_robot.control.robot_controller import RobotController


# Initialize controllers
debris_detector = DebrisDetector()
thermal_analyzer = ThermalAnalyzer()
robot_controller = RobotController()


class RobotStatusView(APIView):
    """Get current robot status including all subsystems."""

    def get(self, request):
        return Response({
            'status': 'operational',
            'subsystems': {
                'tank_motors': robot_controller.get_tank_status(),
                'robot_arm': robot_controller.get_arm_status(),
                'endoscope': robot_controller.get_endoscope_status(),
                'cameras': robot_controller.get_camera_status(),
            },
            'battery_level': robot_controller.get_battery_level(),
            'connection': robot_controller.is_connected(),
        })


class RobotCommandView(APIView):
    """Send raw command to robot."""

    def post(self, request):
        command = request.data.get('command')
        target = request.data.get('target', 'main')

        if not command:
            return Response(
                {'error': 'Command is required'},
                status=status.HTTP_400_BAD_REQUEST
            )

        result = robot_controller.send_command(target, command)
        return Response({'result': result})


class VisionProcessView(APIView):
    """Process image through full CV pipeline."""

    def post(self, request):
        image_data = request.data.get('image')

        if not image_data:
            return Response(
                {'error': 'Image data is required'},
                status=status.HTTP_400_BAD_REQUEST
            )

        # Decode base64 image
        image_bytes = base64.b64decode(image_data)
        nparr = np.frombuffer(image_bytes, np.uint8)

        import cv2
        image = cv2.imdecode(nparr, cv2.IMREAD_COLOR)

        # Full processing pipeline
        debris_results = debris_detector.detect(image)

        return Response({
            'debris_detected': len(debris_results['debris_objects']) > 0,
            'debris_count': len(debris_results['debris_objects']),
            'debris_objects': debris_results['debris_objects'],
            'recommended_actions': debris_results['recommended_actions'],
        })


class DebrisDetectionView(APIView):
    """Detect debris/rocks in image for arm manipulation."""

    def post(self, request):
        image_data = request.data.get('image')

        if not image_data:
            return Response(
                {'error': 'Image data is required'},
                status=status.HTTP_400_BAD_REQUEST
            )

        image_bytes = base64.b64decode(image_data)
        nparr = np.frombuffer(image_bytes, np.uint8)

        import cv2
        image = cv2.imdecode(nparr, cv2.IMREAD_COLOR)

        results = debris_detector.detect(image)

        # Calculate arm movements for each debris object
        arm_commands = []
        for debris in results['debris_objects']:
            cmd = debris_detector.calculate_grab_position(debris)
            arm_commands.append(cmd)

        return Response({
            'debris_objects': results['debris_objects'],
            'arm_commands': arm_commands,
            'processing_time_ms': results['processing_time_ms'],
        })


class ThermalAnalysisView(APIView):
    """Analyze thermal image for human detection."""

    def post(self, request):
        thermal_data = request.data.get('thermal_image')

        if not thermal_data:
            return Response(
                {'error': 'Thermal image data is required'},
                status=status.HTTP_400_BAD_REQUEST
            )

        image_bytes = base64.b64decode(thermal_data)
        nparr = np.frombuffer(image_bytes, np.uint8)

        import cv2
        thermal_image = cv2.imdecode(nparr, cv2.IMREAD_COLOR)

        results = thermal_analyzer.analyze(thermal_image)

        return Response({
            'human_detected': results['human_detected'],
            'heat_signatures': results['heat_signatures'],
            'max_temperature': results['max_temperature'],
            'alert_level': results['alert_level'],
            'recommended_action': results['recommended_action'],
        })


class ArmMoveView(APIView):
    """Move robotic arm to specified position."""

    def post(self, request):
        angles = request.data.get('angles')  # [base, shoulder, elbow, wrist, gripper]

        if not angles or len(angles) != 5:
            return Response(
                {'error': 'Must provide 5 joint angles'},
                status=status.HTTP_400_BAD_REQUEST
            )

        result = robot_controller.move_arm(angles)
        return Response(result)


class ArmGrabView(APIView):
    """Execute grab sequence on detected debris."""

    def post(self, request):
        target_position = request.data.get('position')  # {x, y, z}
        debris_size = request.data.get('size', 'medium')

        if not target_position:
            return Response(
                {'error': 'Target position is required'},
                status=status.HTTP_400_BAD_REQUEST
            )

        result = robot_controller.execute_grab(target_position, debris_size)
        return Response(result)


class ArmHomeView(APIView):
    """Return arm to home position."""

    def post(self, request):
        result = robot_controller.arm_home()
        return Response(result)


class TankMoveView(APIView):
    """Control tank movement."""

    def post(self, request):
        direction = request.data.get('direction')  # forward, backward, left, right
        speed = request.data.get('speed', 128)  # 0-255
        duration = request.data.get('duration', 0)  # 0 = continuous

        if not direction:
            return Response(
                {'error': 'Direction is required'},
                status=status.HTTP_400_BAD_REQUEST
            )

        result = robot_controller.move_tank(direction, speed, duration)
        return Response(result)


class TankStopView(APIView):
    """Emergency stop for tank."""

    def post(self, request):
        result = robot_controller.stop_tank()
        return Response(result)


class EndoscopeDeployView(APIView):
    """Deploy endoscope into debris."""

    def post(self, request):
        depth = request.data.get('depth', 50)  # deployment depth in cm
        angle = request.data.get('angle', 0)  # rotation angle

        result = robot_controller.deploy_endoscope(depth, angle)
        return Response(result)


class EndoscopeRetractView(APIView):
    """Retract endoscope to safe position."""

    def post(self, request):
        result = robot_controller.retract_endoscope()
        return Response(result)


class EndoscopeScanView(APIView):
    """Perform thermal scan with endoscope."""

    def post(self, request):
        scan_pattern = request.data.get('pattern', 'spiral')  # spiral, linear, sweep

        result = robot_controller.endoscope_thermal_scan(scan_pattern)
        return Response(result)


class MissionStartView(APIView):
    """Start rescue mission."""

    def post(self, request):
        mission_type = request.data.get('type', 'search')  # search, clear, rescue
        area = request.data.get('area')  # optional area bounds

        result = robot_controller.start_mission(mission_type, area)
        return Response(result)


class MissionStopView(APIView):
    """Stop current mission."""

    def post(self, request):
        result = robot_controller.stop_mission()
        return Response(result)


class AutoMissionView(APIView):
    """Start fully autonomous rescue mission.

    This combines all systems:
    1. Navigate through debris field
    2. Detect and clear debris with arm
    3. Deploy endoscope to search for survivors
    4. Report findings back to command
    """

    def post(self, request):
        config = request.data.get('config', {})

        result = robot_controller.start_autonomous_mission(config)
        return Response(result)
