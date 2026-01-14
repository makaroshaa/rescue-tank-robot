"""
Thermal Image Analysis for Human Detection in Debris.

This module implements algorithms for detecting human heat signatures
from thermal camera imagery, specifically designed for search and rescue
operations in earthquake debris.

Features:
1. Temperature calibration and normalization
2. Human body temperature range detection (35-42°C)
3. Heat signature shape analysis
4. Motion detection from temporal thermal changes
5. False positive filtering (hot pipes, fire, sun-heated surfaces)

Author: Rescue Robotics Team
"""

import cv2
import numpy as np
from scipy import ndimage
from typing import Dict, List, Tuple, Optional
from collections import deque
import time


class ThermalAnalyzer:
    """
    Thermal image analyzer for human survivor detection.

    Processes thermal imagery from endoscope to identify
    potential human survivors trapped in debris.
    """

    def __init__(self):
        """Initialize thermal analyzer with detection parameters."""
        # Human body temperature range (Celsius)
        self.human_temp_min = 35.0
        self.human_temp_max = 42.0

        # Alert thresholds
        self.high_confidence_temp_min = 36.0
        self.high_confidence_temp_max = 38.5

        # Detection parameters
        self.min_heat_area = 500  # Minimum pixel area for valid detection
        self.max_heat_area = 50000  # Maximum to filter large hot surfaces
        self.min_blob_circularity = 0.2

        # Temperature mapping (assuming 8-bit thermal image)
        # This should be calibrated to actual thermal camera
        self.temp_min = 10.0  # °C corresponding to pixel value 0
        self.temp_max = 50.0  # °C corresponding to pixel value 255

        # Temporal analysis for motion detection
        self.frame_history = deque(maxlen=10)
        self.last_analysis_time = 0

    def analyze(self, thermal_image: np.ndarray) -> Dict:
        """
        Analyze thermal image for human heat signatures.

        Args:
            thermal_image: Thermal image (can be 8-bit grayscale or BGR)

        Returns:
            Dictionary with detection results
        """
        start_time = time.time()

        # Convert to grayscale if needed
        if len(thermal_image.shape) == 3:
            gray = cv2.cvtColor(thermal_image, cv2.COLOR_BGR2GRAY)
        else:
            gray = thermal_image.copy()

        # Store for temporal analysis
        self.frame_history.append(gray.copy())

        # Convert pixel values to temperature
        temp_map = self._pixels_to_temperature(gray)

        # Find regions in human temperature range
        human_range_mask = self._create_human_temp_mask(temp_map)

        # Find connected heat signatures
        heat_signatures = self._find_heat_signatures(
            gray, temp_map, human_range_mask
        )

        # Analyze each signature for human characteristics
        analyzed_signatures = []
        human_detected = False
        max_temp = float(np.max(temp_map))

        for sig in heat_signatures:
            analysis = self._analyze_signature(sig, temp_map, gray)
            analyzed_signatures.append(analysis)

            if analysis['is_human_likely']:
                human_detected = True

        # Check for motion (temporal analysis)
        motion_detected = self._detect_motion()

        # Calculate overall alert level
        alert_level = self._calculate_alert_level(
            analyzed_signatures, motion_detected, max_temp
        )

        # Generate recommended action
        recommended_action = self._generate_recommendation(
            alert_level, analyzed_signatures
        )

        processing_time = (time.time() - start_time) * 1000
        self.last_analysis_time = time.time()

        return {
            'human_detected': human_detected,
            'heat_signatures': analyzed_signatures,
            'max_temperature': max_temp,
            'motion_detected': motion_detected,
            'alert_level': alert_level,
            'recommended_action': recommended_action,
            'processing_time_ms': processing_time,
        }

    def _pixels_to_temperature(self, gray: np.ndarray) -> np.ndarray:
        """
        Convert pixel values to temperature estimates.

        Linear mapping from pixel intensity to temperature range.
        Should be calibrated to actual thermal camera response.
        """
        # Linear interpolation
        temp_range = self.temp_max - self.temp_min
        temp_map = (gray.astype(np.float32) / 255.0) * temp_range + self.temp_min
        return temp_map

    def _create_human_temp_mask(self, temp_map: np.ndarray) -> np.ndarray:
        """
        Create binary mask for human body temperature range.
        """
        mask = np.logical_and(
            temp_map >= self.human_temp_min,
            temp_map <= self.human_temp_max
        ).astype(np.uint8) * 255

        # Morphological operations to clean up
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

        return mask

    def _find_heat_signatures(
        self,
        gray: np.ndarray,
        temp_map: np.ndarray,
        mask: np.ndarray
    ) -> List[Dict]:
        """
        Find and extract individual heat signatures.
        """
        # Find contours
        contours, _ = cv2.findContours(
            mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
        )

        signatures = []

        for i, contour in enumerate(contours):
            area = cv2.contourArea(contour)

            # Filter by area
            if area < self.min_heat_area or area > self.max_heat_area:
                continue

            # Get properties
            rect = cv2.minAreaRect(contour)
            center, (width, height), angle = rect

            # Create mask for this region
            region_mask = np.zeros(gray.shape, dtype=np.uint8)
            cv2.drawContours(region_mask, [contour], -1, 255, -1)

            # Temperature statistics for this region
            region_temps = temp_map[region_mask > 0]

            if len(region_temps) == 0:
                continue

            signatures.append({
                'id': i,
                'contour': contour,
                'center': center,
                'width': width,
                'height': height,
                'area': area,
                'mask': region_mask,
                'mean_temp': float(np.mean(region_temps)),
                'max_temp': float(np.max(region_temps)),
                'min_temp': float(np.min(region_temps)),
                'temp_std': float(np.std(region_temps)),
            })

        return signatures

    def _analyze_signature(
        self,
        signature: Dict,
        temp_map: np.ndarray,
        gray: np.ndarray
    ) -> Dict:
        """
        Analyze a heat signature to determine if it's human.

        Factors considered:
        - Temperature profile (core vs periphery)
        - Shape characteristics
        - Size consistency with human body parts
        - Temperature uniformity
        """
        is_human_likely = False
        confidence = 0.0
        factors = []

        # Factor 1: Temperature in human range
        mean_temp = signature['mean_temp']
        if self.high_confidence_temp_min <= mean_temp <= self.high_confidence_temp_max:
            temp_score = 1.0
        elif self.human_temp_min <= mean_temp <= self.human_temp_max:
            temp_score = 0.7
        else:
            temp_score = 0.1
        factors.append(('temperature', temp_score))
        confidence += temp_score * 0.35

        # Factor 2: Temperature gradient (humans have warmer core)
        gradient_score = self._check_temperature_gradient(
            signature, temp_map
        )
        factors.append(('gradient', gradient_score))
        confidence += gradient_score * 0.2

        # Factor 3: Shape analysis
        shape_score = self._analyze_shape(signature)
        factors.append(('shape', shape_score))
        confidence += shape_score * 0.2

        # Factor 4: Size analysis (consistent with body part)
        size_score = self._analyze_size(signature)
        factors.append(('size', size_score))
        confidence += size_score * 0.15

        # Factor 5: Temperature uniformity
        uniformity_score = self._analyze_uniformity(signature)
        factors.append(('uniformity', uniformity_score))
        confidence += uniformity_score * 0.1

        # Determine if likely human
        is_human_likely = confidence > 0.6

        return {
            'id': signature['id'],
            'center_x': float(signature['center'][0]),
            'center_y': float(signature['center'][1]),
            'area': signature['area'],
            'temperature': signature['mean_temp'],
            'max_temperature': signature['max_temp'],
            'is_human_likely': is_human_likely,
            'confidence': float(confidence),
            'analysis_factors': factors,
        }

    def _check_temperature_gradient(
        self,
        signature: Dict,
        temp_map: np.ndarray
    ) -> float:
        """
        Check if temperature follows human pattern (warmer center).
        """
        mask = signature['mask']
        center = signature['center']

        # Create distance map from center
        y_coords, x_coords = np.where(mask > 0)

        if len(x_coords) == 0:
            return 0.5

        distances = np.sqrt(
            (x_coords - center[0])**2 +
            (y_coords - center[1])**2
        )

        temps = temp_map[mask > 0]

        # Check correlation (negative = warmer center)
        if len(temps) < 10:
            return 0.5

        correlation = np.corrcoef(distances, temps)[0, 1]

        # Negative correlation is good (warmer center)
        if correlation < -0.3:
            return 1.0
        elif correlation < 0:
            return 0.7
        else:
            return 0.3

    def _analyze_shape(self, signature: Dict) -> float:
        """
        Analyze shape for human-like characteristics.

        Humans in debris typically show partial body (hand, arm, head).
        """
        contour = signature['contour']

        # Calculate circularity
        perimeter = cv2.arcLength(contour, True)
        area = signature['area']

        if perimeter == 0:
            return 0.5

        circularity = 4 * np.pi * area / (perimeter ** 2)

        # Humans are moderately circular (not perfect circles or very elongated)
        if 0.3 <= circularity <= 0.8:
            shape_score = 1.0
        elif 0.2 <= circularity < 0.3 or 0.8 < circularity <= 0.9:
            shape_score = 0.7
        else:
            shape_score = 0.4

        # Check convexity
        hull = cv2.convexHull(contour)
        hull_area = cv2.contourArea(hull)
        solidity = area / hull_area if hull_area > 0 else 0

        # Humans have moderate solidity
        if 0.6 <= solidity <= 0.95:
            shape_score = (shape_score + 1.0) / 2
        else:
            shape_score = (shape_score + 0.5) / 2

        return shape_score

    def _analyze_size(self, signature: Dict) -> float:
        """
        Check if size is consistent with human body parts visible through debris.
        """
        area = signature['area']
        width = signature['width']
        height = signature['height']

        # Expected sizes for body parts (in pixels, approximate)
        # Hand: 2000-8000 px, Face: 5000-15000 px, Arm: 3000-12000 px

        if 2000 <= area <= 20000:
            size_score = 1.0
        elif 1000 <= area < 2000 or 20000 < area <= 30000:
            size_score = 0.6
        else:
            size_score = 0.3

        # Aspect ratio check
        aspect = max(width, height) / max(1, min(width, height))
        if aspect < 4:  # Not too elongated
            size_score = (size_score + 0.8) / 2
        else:
            size_score = (size_score + 0.3) / 2

        return size_score

    def _analyze_uniformity(self, signature: Dict) -> float:
        """
        Human skin has relatively uniform temperature.
        """
        temp_std = signature['temp_std']

        # Low variance = more uniform = more likely human skin
        if temp_std < 1.0:
            return 1.0
        elif temp_std < 2.0:
            return 0.8
        elif temp_std < 3.0:
            return 0.5
        else:
            return 0.3

    def _detect_motion(self) -> bool:
        """
        Detect motion from frame history (breathing, movement).

        Subtle motion can indicate a living person.
        """
        if len(self.frame_history) < 3:
            return False

        # Compare recent frames
        current = self.frame_history[-1]
        previous = self.frame_history[-2]
        older = self.frame_history[-3]

        # Calculate frame differences
        diff1 = cv2.absdiff(current, previous)
        diff2 = cv2.absdiff(previous, older)

        # Threshold
        _, thresh1 = cv2.threshold(diff1, 5, 255, cv2.THRESH_BINARY)
        _, thresh2 = cv2.threshold(diff2, 5, 255, cv2.THRESH_BINARY)

        # Count changed pixels
        motion1 = np.sum(thresh1 > 0)
        motion2 = np.sum(thresh2 > 0)

        # Significant motion detected
        total_pixels = current.shape[0] * current.shape[1]
        motion_ratio = (motion1 + motion2) / (2 * total_pixels)

        # Motion between 0.5% and 10% of image suggests small movement (breathing)
        return 0.005 < motion_ratio < 0.1

    def _calculate_alert_level(
        self,
        signatures: List[Dict],
        motion_detected: bool,
        max_temp: float
    ) -> str:
        """
        Calculate overall alert level for rescue team.

        Levels:
        - critical: High confidence human detection
        - high: Possible human detection
        - medium: Heat signature in human range
        - low: No significant findings
        """
        if not signatures:
            return 'low'

        # Find highest confidence human-like signature
        max_confidence = max(
            (s['confidence'] for s in signatures if s['is_human_likely']),
            default=0
        )

        any_human_likely = any(s['is_human_likely'] for s in signatures)

        if any_human_likely and max_confidence > 0.8:
            return 'critical'
        elif any_human_likely and motion_detected:
            return 'critical'
        elif any_human_likely:
            return 'high'
        elif max_confidence > 0.4:
            return 'medium'
        else:
            return 'low'

    def _generate_recommendation(
        self,
        alert_level: str,
        signatures: List[Dict]
    ) -> str:
        """
        Generate recommended action based on analysis.
        """
        if alert_level == 'critical':
            return 'STOP_IMMEDIATELY - Possible survivor detected. Alert rescue team. Avoid disturbing debris.'
        elif alert_level == 'high':
            return 'INVESTIGATE - Possible heat signature detected. Deploy endoscope for closer inspection.'
        elif alert_level == 'medium':
            return 'PROCEED_CAREFULLY - Continue scanning. Mark location for potential investigation.'
        else:
            return 'CONTINUE_SEARCH - No significant findings. Continue systematic search pattern.'

    def generate_thermal_visualization(
        self,
        thermal_image: np.ndarray,
        analysis_result: Dict
    ) -> np.ndarray:
        """
        Generate visualization of thermal analysis for operator display.
        """
        # Convert grayscale to color map
        if len(thermal_image.shape) == 2:
            colored = cv2.applyColorMap(thermal_image, cv2.COLORMAP_JET)
        else:
            colored = thermal_image.copy()

        # Draw detected signatures
        for sig in analysis_result['heat_signatures']:
            center = (int(sig['center_x']), int(sig['center_y']))

            if sig['is_human_likely']:
                # Red circle for potential human
                cv2.circle(colored, center, 30, (0, 0, 255), 3)
                label = f"HUMAN? {sig['confidence']:.1%}"
                cv2.putText(
                    colored, label,
                    (center[0] - 40, center[1] - 40),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2
                )
            else:
                # Yellow circle for other heat sources
                cv2.circle(colored, center, 20, (0, 255, 255), 2)

            # Temperature label
            temp_label = f"{sig['temperature']:.1f}C"
            cv2.putText(
                colored, temp_label,
                (center[0] + 25, center[1]),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1
            )

        # Alert level indicator
        alert_colors = {
            'critical': (0, 0, 255),
            'high': (0, 165, 255),
            'medium': (0, 255, 255),
            'low': (0, 255, 0),
        }
        alert_color = alert_colors.get(analysis_result['alert_level'], (255, 255, 255))

        cv2.putText(
            colored,
            f"ALERT: {analysis_result['alert_level'].upper()}",
            (10, 30),
            cv2.FONT_HERSHEY_SIMPLEX, 1, alert_color, 2
        )

        return colored
