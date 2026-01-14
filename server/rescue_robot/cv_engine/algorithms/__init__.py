"""
Advanced Computer Vision Algorithms for Debris Detection.

This package contains classical CV algorithms implemented
for robust debris detection in earthquake rescue scenarios.
"""

from .edge_detection import AdvancedEdgeDetector
from .contour_analysis import ContourAnalyzer
from .texture_analysis import TextureAnalyzer
from .depth_estimation import MonocularDepthEstimator

__all__ = [
    'AdvancedEdgeDetector',
    'ContourAnalyzer',
    'TextureAnalyzer',
    'MonocularDepthEstimator',
]
