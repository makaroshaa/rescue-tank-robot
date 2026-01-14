"""
Advanced Debris Detection System for Earthquake Rescue Robot.

This module implements a sophisticated multi-stage debris detection pipeline
using classical computer vision techniques. The system is designed to identify
rocks, rubble, and other debris that can be cleared by the robotic arm.

Pipeline stages:
1. Preprocessing - Noise reduction, contrast enhancement
2. Multi-scale edge detection
3. Contour analysis and filtering
4. Texture analysis for material classification
5. 3D position estimation for arm targeting
6. Graspability scoring

Author: Rescue Robotics Team
"""

import cv2
import numpy as np
from scipy import ndimage
from skimage import feature, measure, morphology
from typing import Dict, List, Tuple, Optional
import time

from .algorithms.edge_detection import AdvancedEdgeDetector
from .algorithms.contour_analysis import ContourAnalyzer
from .algorithms.texture_analysis import TextureAnalyzer
from .algorithms.depth_estimation import MonocularDepthEstimator


class DebrisDetector:
    """
    Multi-stage debris detection system using advanced CV algorithms.

    This detector combines multiple classical CV techniques to achieve
    robust debris detection without relying on trained neural networks.
    """

    def __init__(self, config: Optional[Dict] = None):
        """
        Initialize debris detector with configuration.

        Args:
            config: Optional configuration dictionary
        """
        self.config = config or {}

        # Detection parameters
        self.min_area = self.config.get('min_area', 5000)
        self.max_area = self.config.get('max_area', 100000)
        self.contrast_threshold = self.config.get('contrast_threshold', 50)
        self.edge_sensitivity = self.config.get('edge_sensitivity', 0.7)

        # Initialize sub-modules
        self.edge_detector = AdvancedEdgeDetector()
        self.contour_analyzer = ContourAnalyzer()
        self.texture_analyzer = TextureAnalyzer()
        self.depth_estimator = MonocularDepthEstimator()

        # Camera calibration (can be updated)
        self.camera_matrix = np.array([
            [640, 0, 320],
            [0, 640, 240],
            [0, 0, 1]
        ], dtype=np.float32)

    def detect(self, image: np.ndarray) -> Dict:
        """
        Main detection pipeline.

        Args:
            image: BGR image from camera

        Returns:
            Dictionary containing:
                - debris_objects: List of detected debris with properties
                - recommended_actions: Suggested actions for robot
                - processing_time_ms: Time taken for processing
        """
        start_time = time.time()

        # Stage 1: Preprocessing
        preprocessed = self._preprocess(image)

        # Stage 2: Multi-scale edge detection
        edges = self.edge_detector.detect_multi_scale(preprocessed)

        # Stage 3: Contour extraction and analysis
        contours = self.contour_analyzer.extract_debris_contours(
            preprocessed, edges, self.min_area, self.max_area
        )

        # Stage 4: Texture analysis for each candidate
        debris_objects = []
        for i, contour_data in enumerate(contours):
            # Analyze texture to confirm it's debris (rock/rubble)
            texture_score = self.texture_analyzer.analyze_region(
                preprocessed, contour_data['mask']
            )

            if texture_score['is_debris']:
                # Stage 5: Estimate 3D position
                depth_info = self.depth_estimator.estimate_depth(
                    image, contour_data['contour'], self.camera_matrix
                )

                # Stage 6: Calculate graspability
                graspability = self._calculate_graspability(
                    contour_data, texture_score, depth_info
                )

                debris_obj = {
                    'id': i,
                    'center_x': float(contour_data['center'][0]),
                    'center_y': float(contour_data['center'][1]),
                    'width': float(contour_data['width']),
                    'height': float(contour_data['height']),
                    'area': float(contour_data['area']),
                    'rotation_angle': float(contour_data['angle']),
                    'estimated_depth_cm': float(depth_info['depth_cm']),
                    'world_position': depth_info['world_position'],
                    'texture_type': texture_score['material_type'],
                    'roughness': float(texture_score['roughness']),
                    'graspability_score': float(graspability['score']),
                    'graspable': graspability['is_graspable'],
                    'recommended_grip': graspability['grip_type'],
                    'estimated_weight': graspability['weight_class'],
                    'confidence': float(texture_score['confidence']),
                }
                debris_objects.append(debris_obj)

        # Sort by graspability and proximity
        debris_objects.sort(
            key=lambda x: (x['graspable'], -x['graspability_score'], x['estimated_depth_cm']),
            reverse=True
        )

        # Generate recommended actions
        recommended_actions = self._generate_actions(debris_objects)

        processing_time = (time.time() - start_time) * 1000

        return {
            'debris_objects': debris_objects,
            'recommended_actions': recommended_actions,
            'processing_time_ms': processing_time,
            'total_debris_count': len(debris_objects),
            'graspable_count': sum(1 for d in debris_objects if d['graspable']),
        }

    def _preprocess(self, image: np.ndarray) -> np.ndarray:
        """
        Advanced preprocessing pipeline.

        Steps:
        1. Bilateral filtering for edge-preserving noise reduction
        2. CLAHE for adaptive contrast enhancement
        3. Color space optimization
        """
        # Bilateral filter - preserves edges while reducing noise
        denoised = cv2.bilateralFilter(image, 9, 75, 75)

        # Convert to LAB for better contrast handling
        lab = cv2.cvtColor(denoised, cv2.COLOR_BGR2LAB)
        l, a, b = cv2.split(lab)

        # Apply CLAHE (Contrast Limited Adaptive Histogram Equalization)
        clahe = cv2.createCLAHE(clipLimit=3.0, tileGridSize=(8, 8))
        l_enhanced = clahe.apply(l)

        # Merge back
        lab_enhanced = cv2.merge([l_enhanced, a, b])
        enhanced = cv2.cvtColor(lab_enhanced, cv2.COLOR_LAB2BGR)

        return enhanced

    def _calculate_graspability(
        self,
        contour_data: Dict,
        texture_score: Dict,
        depth_info: Dict
    ) -> Dict:
        """
        Calculate how easily the debris can be grasped by the robotic arm.

        Factors considered:
        - Size relative to gripper capacity
        - Shape regularity
        - Surface texture (smooth vs rough)
        - Estimated weight
        - Position accessibility
        """
        score = 0.0
        factors = []

        # Size factor (optimal size range for 5-DOF arm)
        area = contour_data['area']
        if 8000 <= area <= 50000:
            size_score = 1.0
        elif 5000 <= area < 8000 or 50000 < area <= 70000:
            size_score = 0.7
        else:
            size_score = 0.3
        score += size_score * 0.25
        factors.append(('size', size_score))

        # Shape regularity (more regular = easier to grasp)
        circularity = contour_data.get('circularity', 0.5)
        shape_score = min(1.0, circularity * 1.5)
        score += shape_score * 0.2
        factors.append(('shape', shape_score))

        # Aspect ratio (very elongated objects are harder)
        aspect = max(contour_data['width'], contour_data['height']) / \
                 max(1, min(contour_data['width'], contour_data['height']))
        aspect_score = max(0, 1 - (aspect - 1) * 0.2)
        score += aspect_score * 0.15
        factors.append(('aspect', aspect_score))

        # Texture factor (moderate roughness is best for grip)
        roughness = texture_score['roughness']
        if 0.3 <= roughness <= 0.7:
            texture_grip_score = 1.0
        else:
            texture_grip_score = 0.6
        score += texture_grip_score * 0.15
        factors.append(('texture', texture_grip_score))

        # Depth/reachability factor
        depth_cm = depth_info['depth_cm']
        if 20 <= depth_cm <= 60:
            reach_score = 1.0
        elif 10 <= depth_cm < 20 or 60 < depth_cm <= 80:
            reach_score = 0.7
        else:
            reach_score = 0.3
        score += reach_score * 0.25
        factors.append(('reach', reach_score))

        # Determine grip type
        if aspect > 2:
            grip_type = 'parallel'
        elif area > 40000:
            grip_type = 'wide'
        else:
            grip_type = 'pinch'

        # Estimate weight class based on size and material
        if texture_score['material_type'] == 'rock':
            density_factor = 2.5
        elif texture_score['material_type'] == 'concrete':
            density_factor = 2.3
        else:
            density_factor = 1.5

        estimated_volume = (area * depth_info.get('estimated_thickness', 10)) / 1000
        estimated_weight = estimated_volume * density_factor

        if estimated_weight < 100:
            weight_class = 'light'
        elif estimated_weight < 500:
            weight_class = 'medium'
        elif estimated_weight < 1000:
            weight_class = 'heavy'
        else:
            weight_class = 'too_heavy'
            score *= 0.5  # Penalize objects that might be too heavy

        return {
            'score': score,
            'is_graspable': score > 0.5 and weight_class != 'too_heavy',
            'grip_type': grip_type,
            'weight_class': weight_class,
            'factors': factors,
        }

    def _generate_actions(self, debris_objects: List[Dict]) -> List[Dict]:
        """Generate recommended actions based on detected debris."""
        actions = []

        graspable = [d for d in debris_objects if d['graspable']]

        if not graspable:
            if debris_objects:
                actions.append({
                    'type': 'reposition',
                    'reason': 'No graspable debris in current view',
                    'suggestion': 'Move robot to different angle or closer',
                })
            else:
                actions.append({
                    'type': 'scan',
                    'reason': 'No debris detected',
                    'suggestion': 'Perform area scan or move to new location',
                })
            return actions

        # Prioritize by graspability and position
        for i, debris in enumerate(graspable[:3]):  # Top 3 targets
            actions.append({
                'type': 'grab',
                'priority': i + 1,
                'target_id': debris['id'],
                'position': {
                    'x': debris['center_x'],
                    'y': debris['center_y'],
                    'depth_cm': debris['estimated_depth_cm'],
                },
                'grip_type': debris['recommended_grip'],
                'confidence': debris['confidence'],
            })

        return actions

    def calculate_grab_position(self, debris: Dict) -> Dict:
        """
        Calculate arm joint angles to grab specific debris.

        Uses inverse kinematics approximation for 5-DOF arm.
        """
        # Extract world position
        x = debris.get('world_position', {}).get('x', debris['center_x'])
        y = debris.get('world_position', {}).get('y', debris['center_y'])
        z = debris.get('estimated_depth_cm', 40) * 10  # Convert to mm

        # Arm parameters (typical 5-DOF arm)
        L1 = 100  # Base to shoulder (mm)
        L2 = 150  # Upper arm length
        L3 = 150  # Forearm length
        L4 = 80   # Wrist to gripper

        # Simplified inverse kinematics
        # Base rotation (joint 0)
        base_angle = np.degrees(np.arctan2(x - 320, z)) + 90

        # Distance in XZ plane
        r = np.sqrt((x - 320)**2 + z**2)

        # Height adjustment
        target_height = 240 - y  # Invert Y
        height_offset = target_height - L1

        # Reach distance
        reach = np.sqrt(r**2 + height_offset**2)

        # Elbow angle using law of cosines
        cos_elbow = (L2**2 + L3**2 - reach**2) / (2 * L2 * L3)
        cos_elbow = np.clip(cos_elbow, -1, 1)
        elbow_angle = 180 - np.degrees(np.arccos(cos_elbow))

        # Shoulder angle
        alpha = np.arctan2(height_offset, r)
        cos_shoulder = (L2**2 + reach**2 - L3**2) / (2 * L2 * reach)
        cos_shoulder = np.clip(cos_shoulder, -1, 1)
        shoulder_angle = 90 - np.degrees(alpha + np.arccos(cos_shoulder))

        # Wrist angle to keep gripper horizontal
        wrist_angle = 180 - shoulder_angle - elbow_angle + 90

        # Gripper opening based on debris size
        debris_width = debris.get('width', 100)
        gripper_angle = min(180, max(30, debris_width * 0.5 + 20))

        return {
            'angles': [
                np.clip(base_angle, 0, 180),
                np.clip(shoulder_angle, 15, 165),
                np.clip(elbow_angle, 0, 180),
                np.clip(wrist_angle, 0, 180),
                gripper_angle,
            ],
            'reachable': 0 < reach < (L2 + L3 + L4),
            'approach_vector': {'x': x - 320, 'y': height_offset, 'z': z},
        }
