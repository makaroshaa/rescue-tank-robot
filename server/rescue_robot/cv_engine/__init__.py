"""
Computer Vision Engine for Rescue Tank Robot.

This module provides advanced computer vision algorithms for:
- Debris detection and classification
- Graspability analysis for robotic arm
- Thermal image processing for human detection
- Real-time obstacle avoidance

All algorithms are implemented using classical CV techniques (OpenCV)
without deep learning models for reliability in resource-constrained environments.
"""

from .debris_detector import DebrisDetector
from .thermal.thermal_analyzer import ThermalAnalyzer

__all__ = ['DebrisDetector', 'ThermalAnalyzer']
