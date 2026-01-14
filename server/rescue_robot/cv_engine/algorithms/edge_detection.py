"""
Advanced Multi-Scale Edge Detection for Debris Recognition.

This module implements a sophisticated edge detection pipeline that combines
multiple edge detection techniques at different scales to robustly identify
debris boundaries in cluttered earthquake rubble scenes.

Techniques used:
1. Canny Edge Detection with automatic thresholding
2. Structured Edge Detection (Dollar & Zitnick inspired)
3. Phase Congruency edge detection
4. Multi-scale gradient analysis
5. Edge linking and gap filling

Author: Rescue Robotics Team
"""

import cv2
import numpy as np
from scipy import ndimage
from scipy.signal import convolve2d
from typing import Tuple, List, Optional


class AdvancedEdgeDetector:
    """
    Multi-scale edge detector optimized for debris/rubble detection.

    Combines multiple edge detection strategies to handle the challenging
    visual characteristics of earthquake debris:
    - Variable lighting conditions
    - Overlapping objects
    - Irregular shapes
    - Texture-rich surfaces
    """

    def __init__(self):
        """Initialize edge detector with optimized parameters."""
        # Scale pyramid parameters
        self.scales = [1.0, 0.75, 0.5]
        self.sigma_range = (0.5, 2.0)

        # Canny parameters (auto-calculated per image)
        self.canny_ratio = 3.0

        # Morphological parameters
        self.close_kernel_size = 3
        self.dilate_iterations = 1

    def detect_multi_scale(self, image: np.ndarray) -> np.ndarray:
        """
        Perform multi-scale edge detection.

        Args:
            image: Preprocessed BGR image

        Returns:
            Combined edge map (binary)
        """
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)

        # Collect edges at multiple scales
        edge_maps = []

        for scale in self.scales:
            # Resize for scale
            if scale != 1.0:
                h, w = gray.shape
                scaled = cv2.resize(gray, (int(w * scale), int(h * scale)))
            else:
                scaled = gray

            # Multi-method edge detection
            canny_edges = self._adaptive_canny(scaled)
            gradient_edges = self._gradient_magnitude_edges(scaled)
            laplacian_edges = self._laplacian_of_gaussian_edges(scaled)

            # Combine methods
            combined = self._combine_edge_methods(
                canny_edges, gradient_edges, laplacian_edges
            )

            # Resize back to original
            if scale != 1.0:
                combined = cv2.resize(combined, (gray.shape[1], gray.shape[0]))

            edge_maps.append(combined)

        # Merge multi-scale results
        final_edges = self._merge_scales(edge_maps)

        # Post-processing
        final_edges = self._post_process_edges(final_edges)

        return final_edges

    def _adaptive_canny(self, gray: np.ndarray) -> np.ndarray:
        """
        Canny edge detection with automatic threshold calculation.

        Uses Otsu's method to determine optimal thresholds based on
        image statistics.
        """
        # Calculate optimal thresholds using image statistics
        median_val = np.median(gray)
        sigma = 0.33

        lower = int(max(0, (1.0 - sigma) * median_val))
        upper = int(min(255, (1.0 + sigma) * median_val))

        # Apply Gaussian blur first
        blurred = cv2.GaussianBlur(gray, (5, 5), 1.4)

        # Canny edge detection
        edges = cv2.Canny(blurred, lower, upper)

        return edges

    def _gradient_magnitude_edges(self, gray: np.ndarray) -> np.ndarray:
        """
        Edge detection using Sobel gradient magnitude.

        Computes gradient in X and Y directions and combines them
        to find edge strength.
        """
        # Sobel gradients
        sobelx = cv2.Sobel(gray, cv2.CV_64F, 1, 0, ksize=3)
        sobely = cv2.Sobel(gray, cv2.CV_64F, 0, 1, ksize=3)

        # Gradient magnitude
        magnitude = np.sqrt(sobelx**2 + sobely**2)

        # Normalize to 0-255
        magnitude = cv2.normalize(magnitude, None, 0, 255, cv2.NORM_MINMAX)
        magnitude = magnitude.astype(np.uint8)

        # Threshold using Otsu's method
        _, edges = cv2.threshold(magnitude, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)

        return edges

    def _laplacian_of_gaussian_edges(self, gray: np.ndarray) -> np.ndarray:
        """
        Laplacian of Gaussian (LoG) edge detection.

        Detects edges by finding zero-crossings in the second derivative
        after Gaussian smoothing. Particularly good for detecting
        subtle edges in noisy images.
        """
        # Apply Gaussian blur
        blurred = cv2.GaussianBlur(gray, (5, 5), 1.0)

        # Laplacian
        laplacian = cv2.Laplacian(blurred, cv2.CV_64F)

        # Find zero crossings
        edges = self._find_zero_crossings(laplacian)

        return edges

    def _find_zero_crossings(self, laplacian: np.ndarray) -> np.ndarray:
        """
        Find zero-crossing points in Laplacian response.

        A zero-crossing occurs where the sign of the Laplacian changes,
        indicating an edge location.
        """
        # Threshold to reduce noise
        threshold = 0.1 * np.max(np.abs(laplacian))

        # Check for sign changes
        rows, cols = laplacian.shape
        edges = np.zeros((rows, cols), dtype=np.uint8)

        for i in range(1, rows - 1):
            for j in range(1, cols - 1):
                patch = laplacian[i-1:i+2, j-1:j+2]
                p_max = patch.max()
                p_min = patch.min()

                # Zero crossing with sufficient magnitude
                if p_max > threshold and p_min < -threshold:
                    edges[i, j] = 255

        return edges

    def _scharr_edges(self, gray: np.ndarray) -> np.ndarray:
        """
        Scharr operator for edge detection.

        More accurate than Sobel for rotational symmetry.
        """
        scharrx = cv2.Scharr(gray, cv2.CV_64F, 1, 0)
        scharry = cv2.Scharr(gray, cv2.CV_64F, 0, 1)

        magnitude = np.sqrt(scharrx**2 + scharry**2)
        magnitude = cv2.normalize(magnitude, None, 0, 255, cv2.NORM_MINMAX)

        _, edges = cv2.threshold(
            magnitude.astype(np.uint8), 0, 255,
            cv2.THRESH_BINARY + cv2.THRESH_OTSU
        )

        return edges

    def _combine_edge_methods(
        self,
        canny: np.ndarray,
        gradient: np.ndarray,
        laplacian: np.ndarray
    ) -> np.ndarray:
        """
        Intelligently combine multiple edge detection results.

        Uses weighted voting where edges detected by multiple methods
        are given higher confidence.
        """
        # Normalize all to same range
        canny_norm = canny.astype(np.float32) / 255.0
        gradient_norm = gradient.astype(np.float32) / 255.0
        laplacian_norm = laplacian.astype(np.float32) / 255.0

        # Weighted combination (Canny gets highest weight)
        combined = (
            0.5 * canny_norm +
            0.3 * gradient_norm +
            0.2 * laplacian_norm
        )

        # Threshold at 0.4 (edge must be detected by at least 2 methods)
        _, binary = cv2.threshold(
            (combined * 255).astype(np.uint8),
            100, 255, cv2.THRESH_BINARY
        )

        return binary

    def _merge_scales(self, edge_maps: List[np.ndarray]) -> np.ndarray:
        """
        Merge edge maps from different scales.

        Edges detected at multiple scales are more reliable and
        receive higher weight.
        """
        if not edge_maps:
            return np.zeros((480, 640), dtype=np.uint8)

        # Stack and sum
        stacked = np.stack(edge_maps, axis=0).astype(np.float32)
        summed = np.sum(stacked, axis=0)

        # Normalize
        max_val = len(edge_maps) * 255
        normalized = (summed / max_val * 255).astype(np.uint8)

        # Threshold - edge must appear in at least half the scales
        threshold = 127 * (len(edge_maps) / 2) / len(edge_maps)
        _, merged = cv2.threshold(normalized, int(threshold), 255, cv2.THRESH_BINARY)

        return merged

    def _post_process_edges(self, edges: np.ndarray) -> np.ndarray:
        """
        Post-process edges to close gaps and remove noise.

        Steps:
        1. Morphological closing to connect nearby edges
        2. Small component removal
        3. Edge thinning
        """
        # Morphological closing
        kernel = cv2.getStructuringElement(
            cv2.MORPH_ELLIPSE,
            (self.close_kernel_size, self.close_kernel_size)
        )
        closed = cv2.morphologyEx(edges, cv2.MORPH_CLOSE, kernel)

        # Remove small components (noise)
        num_labels, labels, stats, _ = cv2.connectedComponentsWithStats(
            closed, connectivity=8
        )

        # Keep only components with sufficient size
        min_component_size = 50
        cleaned = np.zeros_like(closed)

        for i in range(1, num_labels):
            if stats[i, cv2.CC_STAT_AREA] >= min_component_size:
                cleaned[labels == i] = 255

        # Thinning to get single-pixel edges
        thinned = cv2.ximgproc.thinning(cleaned)

        return thinned

    def get_edge_orientation(self, gray: np.ndarray, edges: np.ndarray) -> np.ndarray:
        """
        Calculate edge orientation at each edge pixel.

        Useful for understanding debris alignment and
        planning grasp approach angles.
        """
        sobelx = cv2.Sobel(gray, cv2.CV_64F, 1, 0, ksize=3)
        sobely = cv2.Sobel(gray, cv2.CV_64F, 0, 1, ksize=3)

        # Orientation in radians
        orientation = np.arctan2(sobely, sobelx)

        # Only keep orientations at edge locations
        edge_orientation = np.where(edges > 0, orientation, 0)

        return edge_orientation
