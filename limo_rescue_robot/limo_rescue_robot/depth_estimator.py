#!/usr/bin/env python3
import numpy as np


class DepthEstimator:
    """
    Estimates robust distance to a person target using torso ROI depth extraction,
    median filtering, outlier rejection, and Exponential Moving Average (EMA) smoothing.
    """

    def __init__(self,
                 alpha: float = 0.30,
                 roi_x_min: float = 0.40,
                 roi_x_max: float = 0.60,
                 roi_y_min: float = 0.25,
                 roi_y_max: float = 0.70,
                 min_range_m: float = 0.30,
                 max_range_m: float = 5.00):
        self.alpha = alpha
        self.roi_x_min = roi_x_min
        self.roi_x_max = roi_x_max
        self.roi_y_min = roi_y_min
        self.roi_y_max = roi_y_max
        self.min_range_m = min_range_m
        self.max_range_m = max_range_m

        self.filtered_depth = None

    def estimate_depth(self, depth_image: np.ndarray, bbox: list):
        """
        Estimate distance to person inside given bounding box [x1, y1, x2, y2].

        Args:
            depth_image: numpy array of depth (uint16 in mm or float32 in m).
            bbox: list [x1, y1, x2, y2].

        Returns:
            (distance_in_meters, valid_pixel_ratio)
        """
        if depth_image is None or depth_image.size == 0 or not bbox:
            return None, 0.0

        x1, y1, x2, y2 = bbox
        bw = max(1, x2 - x1)
        bh = max(1, y2 - y1)

        # Torso ROI calculation
        rx1 = int(x1 + bw * self.roi_x_min)
        rx2 = int(x1 + bw * self.roi_x_max)
        ry1 = int(y1 + bh * self.roi_y_min)
        ry2 = int(y1 + bh * self.roi_y_max)

        h, w = depth_image.shape[:2]
        rx1 = max(0, min(w - 1, rx1))
        rx2 = max(rx1 + 1, min(w, rx2))
        ry1 = max(0, min(h - 1, ry1))
        ry2 = max(ry1 + 1, min(h, ry2))

        roi = depth_image[ry1:ry2, rx1:rx2]
        if roi.size == 0:
            return None, 0.0

        # Convert to float meters depending on dtype
        if roi.dtype == np.uint16:
            roi_m = roi.astype(np.float32) / 1000.0
        elif roi.dtype == np.float32:
            roi_m = roi.copy()
        else:
            roi_m = roi.astype(np.float32)

        # Filter out NaN, Inf, zero, and range bounds
        valid_mask = np.isfinite(roi_m) & (roi_m > self.min_range_m) & (roi_m < self.max_range_m)
        valid_pixels = roi_m[valid_mask]

        total_pixels = roi.size
        valid_ratio = len(valid_pixels) / float(total_pixels)

        if len(valid_pixels) < 5 or valid_ratio < 0.10:
            return None, valid_ratio

        # Calculate robust median
        median_dist = float(np.median(valid_pixels))

        # Apply Exponential Moving Average (EMA) smoothing
        if self.filtered_depth is None:
            self.filtered_depth = median_dist
        else:
            # Reject extreme jumps (> 1.5m in single frame)
            if abs(median_dist - self.filtered_depth) < 1.5:
                self.filtered_depth = self.alpha * median_dist + (1.0 - self.alpha) * self.filtered_depth
            else:
                self.filtered_depth = median_dist

        return self.filtered_depth, valid_ratio

    def reset(self):
        """Reset internal EMA state."""
        self.filtered_depth = None
