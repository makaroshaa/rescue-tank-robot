"""
Monocular Depth Estimation for Debris Localization.

This module implements depth estimation from a single camera image
for determining 3D positions of debris objects for robotic arm targeting.

Techniques used:
1. Size-based depth estimation (known object scaling)
2. Defocus-based depth cues
3. Texture gradient analysis
4. Geometric perspective cues
5. Shadow analysis

Note: Without stereo or depth sensors, these are estimates
based on visual cues and require calibration.

Author: Rescue Robotics Team
"""

import cv2
import numpy as np
from scipy import ndimage
from typing import Dict, List, Tuple, Optional


class MonocularDepthEstimator:
    """
    Monocular depth estimation using visual cues.

    Provides approximate depth information from single camera images
    for debris object localization in 3D space.
    """

    def __init__(self):
        """Initialize depth estimator with calibration parameters."""
        # Camera parameters (should be calibrated)
        self.focal_length = 640  # pixels (approximate for typical webcam)
        self.sensor_width = 3.6  # mm (typical for 1/4" sensor)

        # Reference object sizes for scale (in mm)
        self.reference_sizes = {
            'small_rock': 50,
            'medium_rock': 150,
            'large_rock': 300,
            'rubble': 100,
        }

        # Defocus parameters
        self.defocus_kernel_sizes = [3, 5, 7, 9, 11]

        # Working distance range (mm)
        self.min_depth = 100
        self.max_depth = 1500

    def estimate_depth(
        self,
        image: np.ndarray,
        contour: np.ndarray,
        camera_matrix: np.ndarray
    ) -> Dict:
        """
        Estimate depth of object defined by contour.

        Combines multiple depth cues for more robust estimation.

        Args:
            image: BGR image
            contour: Object contour
            camera_matrix: 3x3 camera intrinsic matrix

        Returns:
            Dictionary with depth estimate and confidence
        """
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)

        # Get contour properties
        area = cv2.contourArea(contour)
        rect = cv2.minAreaRect(contour)
        center, (width, height), angle = rect

        # Create mask for the object
        mask = np.zeros(gray.shape, dtype=np.uint8)
        cv2.drawContours(mask, [contour], -1, 255, -1)

        # Method 1: Size-based depth estimation
        size_depth = self._estimate_depth_from_size(width, height, camera_matrix)

        # Method 2: Defocus-based depth estimation
        defocus_depth = self._estimate_depth_from_defocus(gray, mask)

        # Method 3: Texture gradient depth cue
        texture_depth = self._estimate_depth_from_texture_gradient(gray, mask, center)

        # Method 4: Position-based depth (perspective cue)
        position_depth = self._estimate_depth_from_position(center, image.shape)

        # Combine estimates with confidence weighting
        estimates = [
            (size_depth['depth'], size_depth['confidence']),
            (defocus_depth['depth'], defocus_depth['confidence']),
            (texture_depth['depth'], texture_depth['confidence']),
            (position_depth['depth'], position_depth['confidence']),
        ]

        # Filter out invalid estimates
        valid_estimates = [(d, c) for d, c in estimates if d > 0 and c > 0]

        if not valid_estimates:
            # Fallback to default
            final_depth = 500  # 50cm default
            confidence = 0.3
        else:
            # Weighted average
            total_weight = sum(c for _, c in valid_estimates)
            final_depth = sum(d * c for d, c in valid_estimates) / total_weight
            confidence = total_weight / len(estimates)

        # Clamp to valid range
        final_depth = np.clip(final_depth, self.min_depth, self.max_depth)

        # Calculate world position
        world_position = self._pixel_to_world(
            center, final_depth, camera_matrix
        )

        # Estimate object thickness based on depth and area
        estimated_thickness = self._estimate_thickness(area, final_depth)

        return {
            'depth_mm': final_depth,
            'depth_cm': final_depth / 10,
            'confidence': confidence,
            'world_position': world_position,
            'estimated_thickness': estimated_thickness,
            'method_contributions': {
                'size': size_depth,
                'defocus': defocus_depth,
                'texture': texture_depth,
                'position': position_depth,
            }
        }

    def _estimate_depth_from_size(
        self,
        width: float,
        height: float,
        camera_matrix: np.ndarray
    ) -> Dict:
        """
        Estimate depth based on apparent object size.

        Uses the pinhole camera model:
        depth = (focal_length * real_size) / image_size
        """
        if width == 0 or height == 0:
            return {'depth': 0, 'confidence': 0}

        # Get focal length from camera matrix
        fx = camera_matrix[0, 0]

        # Estimate real-world size based on detected dimensions
        # Assume typical debris size relationship
        apparent_size = max(width, height)

        # For debris, assume medium rock size as reference
        reference_size = self.reference_sizes['medium_rock']

        # Calculate depth using similar triangles
        estimated_depth = (fx * reference_size) / apparent_size

        # Confidence based on size consistency
        aspect_ratio = max(width, height) / min(width, height) if min(width, height) > 0 else 10
        confidence = max(0.1, 1 - (aspect_ratio - 1) * 0.1)

        return {
            'depth': estimated_depth,
            'confidence': confidence * 0.4,  # Size alone is not very reliable
        }

    def _estimate_depth_from_defocus(
        self,
        gray: np.ndarray,
        mask: np.ndarray
    ) -> Dict:
        """
        Estimate depth based on defocus blur.

        Objects at different depths have different blur amounts
        due to depth of field.
        """
        # Calculate blur amount using Laplacian variance
        roi = gray.copy()
        roi[mask == 0] = 0

        # Get bounding box
        x, y, w, h = cv2.boundingRect(mask)
        if w == 0 or h == 0:
            return {'depth': 0, 'confidence': 0}

        roi_cropped = roi[y:y+h, x:x+w]

        # Calculate sharpness at different scales
        sharpness_values = []

        for ksize in self.defocus_kernel_sizes:
            blurred = cv2.GaussianBlur(roi_cropped, (ksize, ksize), 0)
            laplacian = cv2.Laplacian(blurred, cv2.CV_64F)
            sharpness = laplacian.var()
            sharpness_values.append(sharpness)

        if not sharpness_values or max(sharpness_values) == 0:
            return {'depth': 0, 'confidence': 0}

        # Higher sharpness = closer (within depth of field)
        avg_sharpness = np.mean(sharpness_values)

        # Map sharpness to depth (inverse relationship)
        # This is a rough heuristic - should be calibrated
        if avg_sharpness > 1000:
            depth_estimate = 300  # Very sharp = close
        elif avg_sharpness > 500:
            depth_estimate = 500
        elif avg_sharpness > 200:
            depth_estimate = 800
        elif avg_sharpness > 100:
            depth_estimate = 1000
        else:
            depth_estimate = 1200  # Blurry = far

        confidence = 0.3  # Defocus is not very reliable without calibration

        return {
            'depth': depth_estimate,
            'confidence': confidence,
            'sharpness': avg_sharpness,
        }

    def _estimate_depth_from_texture_gradient(
        self,
        gray: np.ndarray,
        mask: np.ndarray,
        center: Tuple[float, float]
    ) -> Dict:
        """
        Estimate depth from texture density gradient.

        Texture appears denser (more detail) at closer depths.
        """
        # Calculate local texture density using gradient magnitude
        grad_x = cv2.Sobel(gray, cv2.CV_64F, 1, 0, ksize=3)
        grad_y = cv2.Sobel(gray, cv2.CV_64F, 0, 1, ksize=3)
        gradient_mag = np.sqrt(grad_x**2 + grad_y**2)

        # Apply mask
        masked_gradient = gradient_mag[mask > 0]

        if len(masked_gradient) == 0:
            return {'depth': 0, 'confidence': 0}

        # Texture density (average gradient)
        texture_density = np.mean(masked_gradient)

        # Map to depth (higher density = closer)
        if texture_density > 50:
            depth_estimate = 400
        elif texture_density > 30:
            depth_estimate = 600
        elif texture_density > 15:
            depth_estimate = 900
        else:
            depth_estimate = 1200

        confidence = 0.25

        return {
            'depth': depth_estimate,
            'confidence': confidence,
            'texture_density': texture_density,
        }

    def _estimate_depth_from_position(
        self,
        center: Tuple[float, float],
        image_shape: Tuple
    ) -> Dict:
        """
        Estimate depth based on vertical position (perspective cue).

        Objects lower in the image tend to be closer (ground plane assumption).
        """
        height = image_shape[0]
        cy = center[1]

        # Normalize vertical position (0 = top, 1 = bottom)
        normalized_y = cy / height

        # Linear mapping - objects at bottom are closer
        # This assumes camera is looking slightly downward at debris
        depth_estimate = self.max_depth - (normalized_y * (self.max_depth - self.min_depth))

        # Confidence is low because this is a weak cue
        confidence = 0.2

        return {
            'depth': depth_estimate,
            'confidence': confidence,
            'normalized_y': normalized_y,
        }

    def _pixel_to_world(
        self,
        pixel_coords: Tuple[float, float],
        depth: float,
        camera_matrix: np.ndarray
    ) -> Dict:
        """
        Convert pixel coordinates to world coordinates.

        Uses pinhole camera model for back-projection.
        """
        fx = camera_matrix[0, 0]
        fy = camera_matrix[1, 1]
        cx = camera_matrix[0, 2]
        cy = camera_matrix[1, 2]

        u, v = pixel_coords

        # Back-project to 3D
        x = (u - cx) * depth / fx
        y = (v - cy) * depth / fy
        z = depth

        return {
            'x': float(x),
            'y': float(y),
            'z': float(z),
        }

    def _estimate_thickness(self, area: float, depth: float) -> float:
        """
        Estimate object thickness based on area and depth.

        Assumes roughly spherical/cubic debris.
        """
        # Calculate apparent size in mm
        apparent_radius = np.sqrt(area / np.pi)

        # Scale by depth to get real size estimate
        real_radius = (apparent_radius * depth) / self.focal_length

        # Thickness is roughly the diameter for debris
        thickness = real_radius * 2

        return float(np.clip(thickness, 10, 300))

    def create_depth_map(
        self,
        image: np.ndarray,
        contours: List[np.ndarray],
        camera_matrix: np.ndarray
    ) -> np.ndarray:
        """
        Create a depth map visualization for multiple objects.

        Args:
            image: BGR image
            contours: List of object contours
            camera_matrix: Camera intrinsic matrix

        Returns:
            Depth map as grayscale image
        """
        depth_map = np.zeros(image.shape[:2], dtype=np.float32)

        for contour in contours:
            depth_info = self.estimate_depth(image, contour, camera_matrix)
            depth = depth_info['depth_mm']

            # Normalize to 0-255 range
            normalized_depth = 255 * (1 - (depth - self.min_depth) /
                                      (self.max_depth - self.min_depth))
            normalized_depth = np.clip(normalized_depth, 0, 255)

            # Fill contour with depth value
            cv2.drawContours(
                depth_map, [contour], -1,
                normalized_depth, -1
            )

        return depth_map.astype(np.uint8)
