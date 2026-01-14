"""
Texture Analysis for Debris Material Classification.

This module implements texture analysis algorithms to classify
debris materials (rock, concrete, metal, wood) and estimate
surface properties relevant to robotic grasping.

Techniques used:
1. Gray-Level Co-occurrence Matrix (GLCM)
2. Local Binary Patterns (LBP)
3. Gabor filter bank responses
4. Statistical texture measures
5. Gradient-based texture features

Author: Rescue Robotics Team
"""

import cv2
import numpy as np
from scipy import ndimage
from skimage.feature import graycomatrix, graycoprops, local_binary_pattern
from typing import Dict, List, Tuple, Optional


class TextureAnalyzer:
    """
    Multi-feature texture analyzer for debris classification.

    Determines material type and surface properties to assist
    in grasp planning and debris handling.
    """

    def __init__(self):
        """Initialize texture analyzer with feature extractors."""
        # GLCM parameters
        self.glcm_distances = [1, 3, 5]
        self.glcm_angles = [0, np.pi/4, np.pi/2, 3*np.pi/4]

        # LBP parameters
        self.lbp_radius = 3
        self.lbp_n_points = 8 * self.lbp_radius

        # Gabor filter bank parameters
        self.gabor_frequencies = [0.1, 0.2, 0.3, 0.4]
        self.gabor_orientations = np.arange(0, np.pi, np.pi/4)

        # Material classification thresholds (empirically determined)
        self.material_profiles = {
            'rock': {
                'contrast_range': (50, 200),
                'homogeneity_range': (0.1, 0.4),
                'energy_range': (0.001, 0.05),
                'roughness_range': (0.4, 0.8),
            },
            'concrete': {
                'contrast_range': (30, 150),
                'homogeneity_range': (0.2, 0.5),
                'energy_range': (0.01, 0.1),
                'roughness_range': (0.3, 0.6),
            },
            'metal': {
                'contrast_range': (10, 80),
                'homogeneity_range': (0.5, 0.9),
                'energy_range': (0.1, 0.5),
                'roughness_range': (0.1, 0.3),
            },
            'wood': {
                'contrast_range': (40, 120),
                'homogeneity_range': (0.3, 0.6),
                'energy_range': (0.02, 0.15),
                'roughness_range': (0.35, 0.55),
            },
        }

    def analyze_region(
        self,
        image: np.ndarray,
        mask: np.ndarray
    ) -> Dict:
        """
        Analyze texture within masked region.

        Args:
            image: BGR image
            mask: Binary mask of region to analyze

        Returns:
            Dictionary with texture analysis results
        """
        # Extract region of interest
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)

        # Apply mask
        roi = cv2.bitwise_and(gray, gray, mask=mask)

        # Get bounding box for efficiency
        x, y, w, h = cv2.boundingRect(mask)
        roi_cropped = roi[y:y+h, x:x+w]
        mask_cropped = mask[y:y+h, x:x+w]

        if roi_cropped.size == 0 or np.sum(mask_cropped) < 100:
            return self._default_result()

        # Compute texture features
        glcm_features = self._compute_glcm_features(roi_cropped, mask_cropped)
        lbp_features = self._compute_lbp_features(roi_cropped, mask_cropped)
        gabor_features = self._compute_gabor_features(roi_cropped, mask_cropped)
        statistical_features = self._compute_statistical_features(roi_cropped, mask_cropped)

        # Combine all features
        all_features = {
            **glcm_features,
            **lbp_features,
            **gabor_features,
            **statistical_features,
        }

        # Classify material
        material_type, material_confidence = self._classify_material(all_features)

        # Estimate surface roughness
        roughness = self._estimate_roughness(all_features)

        # Determine if it's debris
        is_debris = self._is_debris(all_features, material_type)

        return {
            'is_debris': is_debris,
            'material_type': material_type,
            'confidence': material_confidence,
            'roughness': roughness,
            'features': all_features,
        }

    def _compute_glcm_features(
        self,
        roi: np.ndarray,
        mask: np.ndarray
    ) -> Dict:
        """
        Compute Gray-Level Co-occurrence Matrix features.

        GLCM captures spatial relationships between pixel intensities,
        providing rich texture descriptors.
        """
        # Quantize to reduce computation (64 levels)
        quantized = (roi / 4).astype(np.uint8)

        # Compute GLCM for multiple distances and angles
        glcm = graycomatrix(
            quantized,
            distances=self.glcm_distances,
            angles=self.glcm_angles,
            levels=64,
            symmetric=True,
            normed=True
        )

        # Extract properties
        contrast = graycoprops(glcm, 'contrast')
        homogeneity = graycoprops(glcm, 'homogeneity')
        energy = graycoprops(glcm, 'energy')
        correlation = graycoprops(glcm, 'correlation')
        dissimilarity = graycoprops(glcm, 'dissimilarity')

        return {
            'glcm_contrast': float(np.mean(contrast)),
            'glcm_homogeneity': float(np.mean(homogeneity)),
            'glcm_energy': float(np.mean(energy)),
            'glcm_correlation': float(np.mean(correlation)),
            'glcm_dissimilarity': float(np.mean(dissimilarity)),
            'glcm_contrast_std': float(np.std(contrast)),
            'glcm_homogeneity_std': float(np.std(homogeneity)),
        }

    def _compute_lbp_features(
        self,
        roi: np.ndarray,
        mask: np.ndarray
    ) -> Dict:
        """
        Compute Local Binary Pattern features.

        LBP captures local texture patterns and is robust to
        monotonic illumination changes.
        """
        # Compute LBP
        lbp = local_binary_pattern(
            roi,
            self.lbp_n_points,
            self.lbp_radius,
            method='uniform'
        )

        # Apply mask
        lbp_masked = lbp[mask > 0]

        if len(lbp_masked) == 0:
            return {'lbp_mean': 0, 'lbp_std': 0, 'lbp_uniformity': 0}

        # Compute histogram
        n_bins = self.lbp_n_points + 2
        hist, _ = np.histogram(
            lbp_masked,
            bins=n_bins,
            range=(0, n_bins),
            density=True
        )

        # Features from histogram
        lbp_uniformity = np.sum(hist ** 2)  # Energy/uniformity

        return {
            'lbp_mean': float(np.mean(lbp_masked)),
            'lbp_std': float(np.std(lbp_masked)),
            'lbp_uniformity': float(lbp_uniformity),
            'lbp_entropy': float(-np.sum(hist * np.log2(hist + 1e-10))),
        }

    def _compute_gabor_features(
        self,
        roi: np.ndarray,
        mask: np.ndarray
    ) -> Dict:
        """
        Compute Gabor filter bank responses.

        Gabor filters detect texture patterns at specific
        frequencies and orientations, similar to human vision.
        """
        gabor_responses = []

        for frequency in self.gabor_frequencies:
            for theta in self.gabor_orientations:
                # Create Gabor kernel
                kernel = cv2.getGaborKernel(
                    (21, 21),
                    sigma=4.0,
                    theta=theta,
                    lambd=1.0/frequency,
                    gamma=0.5,
                    psi=0
                )

                # Apply filter
                filtered = cv2.filter2D(roi, cv2.CV_64F, kernel)

                # Get masked response
                response_masked = filtered[mask > 0]

                if len(response_masked) > 0:
                    gabor_responses.append({
                        'mean': np.mean(np.abs(response_masked)),
                        'std': np.std(response_masked),
                        'energy': np.mean(response_masked ** 2),
                    })

        if not gabor_responses:
            return {
                'gabor_mean_response': 0,
                'gabor_std_response': 0,
                'gabor_energy': 0,
            }

        # Aggregate Gabor features
        return {
            'gabor_mean_response': float(np.mean([r['mean'] for r in gabor_responses])),
            'gabor_std_response': float(np.mean([r['std'] for r in gabor_responses])),
            'gabor_energy': float(np.mean([r['energy'] for r in gabor_responses])),
            'gabor_max_response': float(max(r['mean'] for r in gabor_responses)),
        }

    def _compute_statistical_features(
        self,
        roi: np.ndarray,
        mask: np.ndarray
    ) -> Dict:
        """
        Compute statistical texture measures.

        Simple but effective features based on pixel intensity
        statistics within the region.
        """
        pixels = roi[mask > 0]

        if len(pixels) == 0:
            return self._default_statistical_features()

        # Basic statistics
        mean_intensity = np.mean(pixels)
        std_intensity = np.std(pixels)
        skewness = self._calculate_skewness(pixels)
        kurtosis = self._calculate_kurtosis(pixels)

        # Range-based features
        intensity_range = np.ptp(pixels)
        percentile_90_10 = np.percentile(pixels, 90) - np.percentile(pixels, 10)

        # Gradient-based roughness
        grad_x = cv2.Sobel(roi, cv2.CV_64F, 1, 0, ksize=3)
        grad_y = cv2.Sobel(roi, cv2.CV_64F, 0, 1, ksize=3)
        gradient_magnitude = np.sqrt(grad_x**2 + grad_y**2)
        grad_masked = gradient_magnitude[mask > 0]
        gradient_mean = np.mean(grad_masked) if len(grad_masked) > 0 else 0

        # Laplacian variance (focus/sharpness measure)
        laplacian = cv2.Laplacian(roi, cv2.CV_64F)
        laplacian_masked = laplacian[mask > 0]
        laplacian_var = np.var(laplacian_masked) if len(laplacian_masked) > 0 else 0

        return {
            'stat_mean': float(mean_intensity),
            'stat_std': float(std_intensity),
            'stat_skewness': float(skewness),
            'stat_kurtosis': float(kurtosis),
            'stat_range': float(intensity_range),
            'stat_percentile_range': float(percentile_90_10),
            'stat_gradient_mean': float(gradient_mean),
            'stat_laplacian_var': float(laplacian_var),
        }

    def _calculate_skewness(self, data: np.ndarray) -> float:
        """Calculate skewness of distribution."""
        n = len(data)
        mean = np.mean(data)
        std = np.std(data)
        if std == 0:
            return 0
        return np.sum((data - mean) ** 3) / (n * std ** 3)

    def _calculate_kurtosis(self, data: np.ndarray) -> float:
        """Calculate kurtosis of distribution."""
        n = len(data)
        mean = np.mean(data)
        std = np.std(data)
        if std == 0:
            return 0
        return np.sum((data - mean) ** 4) / (n * std ** 4) - 3

    def _classify_material(self, features: Dict) -> Tuple[str, float]:
        """
        Classify material type based on texture features.

        Uses feature matching against known material profiles.
        """
        best_material = 'unknown'
        best_score = 0

        for material, profile in self.material_profiles.items():
            score = 0
            checks = 0

            # Check contrast
            if 'contrast_range' in profile:
                contrast = features.get('glcm_contrast', 0)
                if profile['contrast_range'][0] <= contrast <= profile['contrast_range'][1]:
                    score += 1
                checks += 1

            # Check homogeneity
            if 'homogeneity_range' in profile:
                homogeneity = features.get('glcm_homogeneity', 0)
                if profile['homogeneity_range'][0] <= homogeneity <= profile['homogeneity_range'][1]:
                    score += 1
                checks += 1

            # Check energy
            if 'energy_range' in profile:
                energy = features.get('glcm_energy', 0)
                if profile['energy_range'][0] <= energy <= profile['energy_range'][1]:
                    score += 1
                checks += 1

            # Calculate match percentage
            if checks > 0:
                match_score = score / checks
                if match_score > best_score:
                    best_score = match_score
                    best_material = material

        return best_material, best_score

    def _estimate_roughness(self, features: Dict) -> float:
        """
        Estimate surface roughness from texture features.

        Returns value between 0 (smooth) and 1 (very rough).
        """
        # Combine multiple roughness indicators
        factors = []

        # Gradient-based roughness
        grad_mean = features.get('stat_gradient_mean', 0)
        grad_roughness = min(1.0, grad_mean / 100)
        factors.append(grad_roughness)

        # GLCM contrast (higher = rougher)
        contrast = features.get('glcm_contrast', 0)
        contrast_roughness = min(1.0, contrast / 200)
        factors.append(contrast_roughness)

        # Inverse of homogeneity (lower homogeneity = rougher)
        homogeneity = features.get('glcm_homogeneity', 0.5)
        homogeneity_roughness = 1 - homogeneity
        factors.append(homogeneity_roughness)

        # LBP variance
        lbp_std = features.get('lbp_std', 0)
        lbp_roughness = min(1.0, lbp_std / 10)
        factors.append(lbp_roughness)

        # Average all factors
        return float(np.mean(factors))

    def _is_debris(self, features: Dict, material_type: str) -> bool:
        """
        Determine if the region contains debris.

        Debris typically has:
        - Irregular texture
        - Non-smooth surface
        - Rock/concrete/rubble material
        """
        # Material check
        debris_materials = {'rock', 'concrete', 'unknown'}
        if material_type not in debris_materials:
            return False

        # Texture irregularity check
        homogeneity = features.get('glcm_homogeneity', 1)
        if homogeneity > 0.8:  # Too uniform to be debris
            return False

        # Size/contrast check
        contrast = features.get('glcm_contrast', 0)
        if contrast < 20:  # Not enough texture variation
            return False

        return True

    def _default_result(self) -> Dict:
        """Return default result for invalid regions."""
        return {
            'is_debris': False,
            'material_type': 'unknown',
            'confidence': 0.0,
            'roughness': 0.0,
            'features': {},
        }

    def _default_statistical_features(self) -> Dict:
        """Return default statistical features."""
        return {
            'stat_mean': 0,
            'stat_std': 0,
            'stat_skewness': 0,
            'stat_kurtosis': 0,
            'stat_range': 0,
            'stat_percentile_range': 0,
            'stat_gradient_mean': 0,
            'stat_laplacian_var': 0,
        }
