"""
Advanced Contour Analysis for Debris Segmentation.

This module implements sophisticated contour extraction and analysis
algorithms for identifying individual debris objects from edge maps.

Features:
- Hierarchical contour extraction
- Convexity defect analysis
- Shape descriptor computation
- Object separation using watershed
- Contour approximation and simplification

Author: Rescue Robotics Team
"""

import cv2
import numpy as np
from scipy import ndimage
from skimage import morphology, segmentation, measure
from typing import Dict, List, Tuple, Optional


class ContourAnalyzer:
    """
    Advanced contour analysis for debris object segmentation.

    Handles the complex task of separating overlapping debris objects
    and computing shape properties for graspability analysis.
    """

    def __init__(self):
        """Initialize contour analyzer."""
        self.min_contour_points = 5
        self.approximation_epsilon = 0.02
        self.convexity_threshold = 0.7

    def extract_debris_contours(
        self,
        image: np.ndarray,
        edges: np.ndarray,
        min_area: int,
        max_area: int
    ) -> List[Dict]:
        """
        Extract and analyze contours from edge map.

        Args:
            image: Original BGR image
            edges: Binary edge map
            min_area: Minimum contour area to consider
            max_area: Maximum contour area to consider

        Returns:
            List of contour data dictionaries
        """
        # Fill edge regions
        filled = self._fill_edge_regions(edges)

        # Apply watershed for overlapping object separation
        separated = self._watershed_separation(image, filled)

        # Find contours
        contours, hierarchy = cv2.findContours(
            separated, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
        )

        # Analyze each contour
        debris_contours = []

        for i, contour in enumerate(contours):
            area = cv2.contourArea(contour)

            # Filter by area
            if area < min_area or area > max_area:
                continue

            # Compute contour properties
            contour_data = self._analyze_contour(contour, image, i)

            if contour_data:
                debris_contours.append(contour_data)

        return debris_contours

    def _fill_edge_regions(self, edges: np.ndarray) -> np.ndarray:
        """
        Fill regions enclosed by edges.

        Uses morphological operations to close small gaps
        and flood fill to create solid regions.
        """
        # Dilate to close gaps
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        dilated = cv2.dilate(edges, kernel, iterations=2)

        # Flood fill from corners (background)
        h, w = dilated.shape
        mask = np.zeros((h + 2, w + 2), dtype=np.uint8)

        filled = dilated.copy()
        cv2.floodFill(filled, mask, (0, 0), 255)

        # Invert to get filled regions
        filled_inv = cv2.bitwise_not(filled)

        # Combine with original edges
        result = cv2.bitwise_or(edges, filled_inv)

        # Clean up
        kernel_small = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
        result = cv2.morphologyEx(result, cv2.MORPH_OPEN, kernel_small)

        return result

    def _watershed_separation(
        self,
        image: np.ndarray,
        binary_mask: np.ndarray
    ) -> np.ndarray:
        """
        Use watershed algorithm to separate touching/overlapping objects.

        This is crucial for debris scenes where rocks/rubble pieces
        are often in contact.
        """
        # Distance transform
        dist_transform = cv2.distanceTransform(binary_mask, cv2.DIST_L2, 5)

        # Normalize
        cv2.normalize(dist_transform, dist_transform, 0, 1.0, cv2.NORM_MINMAX)

        # Threshold to get sure foreground
        _, sure_fg = cv2.threshold(dist_transform, 0.5, 1.0, cv2.THRESH_BINARY)
        sure_fg = (sure_fg * 255).astype(np.uint8)

        # Sure background - dilated version
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))
        sure_bg = cv2.dilate(binary_mask, kernel, iterations=3)

        # Unknown region
        unknown = cv2.subtract(sure_bg, sure_fg)

        # Marker labeling
        _, markers = cv2.connectedComponents(sure_fg)
        markers = markers + 1
        markers[unknown == 255] = 0

        # Apply watershed
        markers = cv2.watershed(image, markers)

        # Create output mask
        result = np.zeros_like(binary_mask)
        result[markers > 1] = 255

        return result

    def _analyze_contour(
        self,
        contour: np.ndarray,
        image: np.ndarray,
        idx: int
    ) -> Optional[Dict]:
        """
        Perform comprehensive analysis of a single contour.

        Computes:
        - Bounding box and center
        - Shape descriptors
        - Convexity measures
        - Moment-based features
        """
        if len(contour) < self.min_contour_points:
            return None

        # Basic properties
        area = cv2.contourArea(contour)
        perimeter = cv2.arcLength(contour, True)

        if perimeter == 0:
            return None

        # Bounding rectangle (rotated)
        rect = cv2.minAreaRect(contour)
        center, (width, height), angle = rect

        # Ensure width > height for consistency
        if height > width:
            width, height = height, width
            angle = angle + 90

        # Circularity (how circular the shape is)
        circularity = 4 * np.pi * area / (perimeter ** 2)

        # Convex hull analysis
        hull = cv2.convexHull(contour)
        hull_area = cv2.contourArea(hull)
        solidity = area / hull_area if hull_area > 0 else 0

        # Convexity defects
        hull_indices = cv2.convexHull(contour, returnPoints=False)
        if len(hull_indices) > 3:
            defects = cv2.convexityDefects(contour, hull_indices)
            defect_count = len(defects) if defects is not None else 0
        else:
            defect_count = 0

        # Moments for additional shape analysis
        moments = cv2.moments(contour)

        # Hu moments (rotation invariant)
        hu_moments = cv2.HuMoments(moments).flatten()

        # Aspect ratio
        aspect_ratio = width / height if height > 0 else 1

        # Extent (object area / bounding box area)
        bbox_area = width * height
        extent = area / bbox_area if bbox_area > 0 else 0

        # Create mask for this contour
        mask = np.zeros(image.shape[:2], dtype=np.uint8)
        cv2.drawContours(mask, [contour], -1, 255, -1)

        # Equivalent diameter
        equiv_diameter = np.sqrt(4 * area / np.pi)

        return {
            'contour': contour,
            'center': center,
            'width': width,
            'height': height,
            'angle': angle,
            'area': area,
            'perimeter': perimeter,
            'circularity': circularity,
            'solidity': solidity,
            'convexity_defects': defect_count,
            'aspect_ratio': aspect_ratio,
            'extent': extent,
            'equiv_diameter': equiv_diameter,
            'hu_moments': hu_moments.tolist(),
            'mask': mask,
        }

    def find_grasp_points(self, contour_data: Dict) -> List[Dict]:
        """
        Identify optimal grasp points on the contour.

        Uses contour analysis to find points where the gripper
        can make stable contact.
        """
        contour = contour_data['contour']
        grasp_points = []

        # Method 1: Find parallel edges (good for parallel gripper)
        parallel_pairs = self._find_parallel_edges(contour)
        for pair in parallel_pairs:
            grasp_points.append({
                'type': 'parallel',
                'point1': pair[0],
                'point2': pair[1],
                'width': pair[2],
                'quality': pair[3],
            })

        # Method 2: Find local minima in distance from center (pinch points)
        pinch_points = self._find_pinch_points(contour, contour_data['center'])
        for point in pinch_points:
            grasp_points.append({
                'type': 'pinch',
                'point': point[0],
                'approach_angle': point[1],
                'quality': point[2],
            })

        # Sort by quality
        grasp_points.sort(key=lambda x: x['quality'], reverse=True)

        return grasp_points[:5]  # Return top 5 grasp points

    def _find_parallel_edges(
        self,
        contour: np.ndarray
    ) -> List[Tuple]:
        """
        Find pairs of approximately parallel edge segments.

        These make good grasp locations for a parallel gripper.
        """
        # Approximate contour to get line segments
        epsilon = 0.02 * cv2.arcLength(contour, True)
        approx = cv2.approxPolyDP(contour, epsilon, True)

        if len(approx) < 4:
            return []

        parallel_pairs = []
        points = approx.reshape(-1, 2)
        n = len(points)

        # Check each pair of non-adjacent segments
        for i in range(n):
            p1 = points[i]
            p2 = points[(i + 1) % n]
            vec1 = p2 - p1
            len1 = np.linalg.norm(vec1)

            if len1 < 10:
                continue

            for j in range(i + 2, n):
                if (j + 1) % n == i:
                    continue

                p3 = points[j]
                p4 = points[(j + 1) % n]
                vec2 = p4 - p3
                len2 = np.linalg.norm(vec2)

                if len2 < 10:
                    continue

                # Check parallelism (dot product of normalized vectors)
                dot = np.abs(np.dot(vec1, vec2) / (len1 * len2))

                if dot > 0.9:  # Nearly parallel
                    # Calculate distance between segments
                    mid1 = (p1 + p2) / 2
                    mid2 = (p3 + p4) / 2
                    dist = np.linalg.norm(mid2 - mid1)

                    # Quality based on parallelism and segment length
                    quality = dot * min(len1, len2) / 100

                    parallel_pairs.append((
                        mid1.tolist(),
                        mid2.tolist(),
                        dist,
                        quality
                    ))

        return parallel_pairs

    def _find_pinch_points(
        self,
        contour: np.ndarray,
        center: Tuple[float, float]
    ) -> List[Tuple]:
        """
        Find points where contour comes closest to center.

        These narrow sections are good for pinch grasping.
        """
        pinch_points = []
        contour_points = contour.reshape(-1, 2)

        # Calculate distance from center for each point
        center_arr = np.array(center)
        distances = np.linalg.norm(contour_points - center_arr, axis=1)

        # Find local minima in distance
        for i in range(1, len(distances) - 1):
            if distances[i] < distances[i-1] and distances[i] < distances[i+1]:
                # Local minimum - potential pinch point
                point = contour_points[i]

                # Calculate approach angle (perpendicular to contour)
                prev_point = contour_points[i-1]
                next_point = contour_points[i+1]
                tangent = next_point - prev_point
                normal = np.array([-tangent[1], tangent[0]])
                approach_angle = np.degrees(np.arctan2(normal[1], normal[0]))

                # Quality based on how much narrower than average
                quality = 1 - (distances[i] / np.mean(distances))

                pinch_points.append((
                    point.tolist(),
                    approach_angle,
                    max(0, quality)
                ))

        return pinch_points

    def merge_overlapping_contours(
        self,
        contours: List[Dict],
        overlap_threshold: float = 0.3
    ) -> List[Dict]:
        """
        Merge contours that significantly overlap.

        Handles cases where watershed over-segments objects.
        """
        if len(contours) <= 1:
            return contours

        merged = []
        used = set()

        for i, c1 in enumerate(contours):
            if i in used:
                continue

            current_mask = c1['mask'].copy()

            for j, c2 in enumerate(contours):
                if i == j or j in used:
                    continue

                # Calculate overlap
                intersection = cv2.bitwise_and(c1['mask'], c2['mask'])
                union = cv2.bitwise_or(c1['mask'], c2['mask'])

                iou = np.sum(intersection) / np.sum(union) if np.sum(union) > 0 else 0

                if iou > overlap_threshold:
                    # Merge masks
                    current_mask = cv2.bitwise_or(current_mask, c2['mask'])
                    used.add(j)

            # Create new contour from merged mask
            new_contours, _ = cv2.findContours(
                current_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
            )

            if new_contours:
                largest = max(new_contours, key=cv2.contourArea)
                # Re-analyze the merged contour
                # (simplified - would call _analyze_contour in full implementation)
                c1['contour'] = largest
                c1['mask'] = current_mask
                merged.append(c1)

            used.add(i)

        return merged
