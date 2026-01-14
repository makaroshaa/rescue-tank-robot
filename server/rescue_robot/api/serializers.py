"""
Serializers for Rescue Tank Robot API.
"""

from rest_framework import serializers


class DebrisObjectSerializer(serializers.Serializer):
    """Serializer for detected debris objects."""
    id = serializers.IntegerField()
    center_x = serializers.FloatField()
    center_y = serializers.FloatField()
    width = serializers.FloatField()
    height = serializers.FloatField()
    area = serializers.FloatField()
    confidence = serializers.FloatField()
    graspable = serializers.BooleanField()
    estimated_weight = serializers.CharField()


class HeatSignatureSerializer(serializers.Serializer):
    """Serializer for thermal heat signatures."""
    id = serializers.IntegerField()
    center_x = serializers.FloatField()
    center_y = serializers.FloatField()
    temperature = serializers.FloatField()
    area = serializers.FloatField()
    is_human_likely = serializers.BooleanField()
    confidence = serializers.FloatField()


class ArmPositionSerializer(serializers.Serializer):
    """Serializer for robotic arm position."""
    base = serializers.FloatField(min_value=0, max_value=180)
    shoulder = serializers.FloatField(min_value=15, max_value=165)
    elbow = serializers.FloatField(min_value=0, max_value=180)
    wrist = serializers.FloatField(min_value=0, max_value=180)
    gripper = serializers.FloatField(min_value=0, max_value=180)


class TankMoveCommandSerializer(serializers.Serializer):
    """Serializer for tank movement commands."""
    direction = serializers.ChoiceField(
        choices=['forward', 'backward', 'left', 'right', 'rotate_cw', 'rotate_ccw']
    )
    speed = serializers.IntegerField(min_value=0, max_value=255, default=128)
    duration = serializers.IntegerField(min_value=0, default=0)


class MissionConfigSerializer(serializers.Serializer):
    """Serializer for mission configuration."""
    mission_type = serializers.ChoiceField(
        choices=['search', 'clear', 'rescue', 'autonomous']
    )
    area_bounds = serializers.DictField(required=False)
    priority = serializers.ChoiceField(
        choices=['speed', 'thorough', 'balanced'],
        default='balanced'
    )
    human_detection_sensitivity = serializers.FloatField(
        min_value=0.0, max_value=1.0, default=0.8
    )
