#!/usr/bin/env python3
import time
import numpy as np


def compute_iou(boxA, boxB):
    """Compute Intersection over Union (IoU) of two bounding boxes [x1, y1, x2, y2]."""
    xA = max(boxA[0], boxB[0])
    yA = max(boxA[1], boxB[1])
    xB = min(boxA[2], boxB[2])
    yB = min(boxA[3], boxB[3])

    interArea = max(0, xB - xA) * max(0, yB - yA)
    boxAArea = (boxA[2] - boxA[0]) * (boxA[3] - boxA[1])
    boxBArea = (boxB[2] - boxB[0]) * (boxB[3] - boxB[1])

    iou = interArea / float(boxAArea + boxBArea - interArea + 1e-6)
    return iou


class TargetTracker:
    """
    Tracks a single primary target person across frames with spatial & depth continuity.
    Strictly prevents target switching and ensures zero-motion fallback upon target loss.
    """

    def __init__(self, target_lost_timeout_sec: float = 0.50, iou_threshold: float = 0.20):
        self.target_lost_timeout_sec = target_lost_timeout_sec
        self.iou_threshold = iou_threshold

        self.target_id = 1
        self.locked_bbox = None
        self.locked_depth = None
        self.last_seen_time = 0.0
        self.is_locked = False

    def update(self, detections, depth_estimator, depth_image, image_shape):
        """
        Update tracker with current frame detections.

        Args:
            detections: List of detection dicts [{'bbox': [x1,y1,x2,y2], 'confidence': float}]
            depth_estimator: Instance of DepthEstimator
            depth_image: Depth numpy array image
            image_shape: (height, width) tuple

        Returns:
            Dict representing the locked target or None if no valid target.
        """
        now = time.time()
        img_h, img_w = image_shape[:2]
        img_center_x = img_w / 2.0

        # Calculate metrics for each detection
        valid_candidates = []
        for det in detections:
            bbox = det['bbox']
            dist, valid_ratio = depth_estimator.estimate_depth(depth_image, bbox)
            box_cx = (bbox[0] + bbox[2]) / 2.0
            horizontal_offset = abs(box_cx - img_center_x) / (img_w / 2.0)
            area = (bbox[2] - bbox[0]) * (bbox[3] - bbox[1])

            if dist is not None and 0.5 <= dist <= 4.0 and valid_ratio > 0.15:
                valid_candidates.append({
                    'bbox': bbox,
                    'confidence': det['confidence'],
                    'distance': dist,
                    'horizontal_offset': horizontal_offset,
                    'area': area
                })

        # If currently locked, attempt to match with existing target
        if self.is_locked:
            best_match = None
            best_score = -1.0

            for candidate in valid_candidates:
                iou = compute_iou(self.locked_bbox, candidate['bbox'])
                dist_diff = abs(candidate['distance'] - self.locked_depth) if self.locked_depth else 0.0

                # Score based on high IoU and consistent depth
                score = iou - (dist_diff * 0.2)
                if iou >= self.iou_threshold or (iou > 0.05 and dist_diff < 0.5):
                    if score > best_score:
                        best_score = score
                        best_match = candidate

            if best_match is not None:
                self.locked_bbox = best_match['bbox']
                self.locked_depth = best_match['distance']
                self.last_seen_time = now
                best_match['target_id'] = self.target_id
                return best_match

            # Target lost check
            if now - self.last_seen_time > self.target_lost_timeout_sec:
                self.is_locked = False
                self.locked_bbox = None
                self.locked_depth = None
                return None
            else:
                # Hold last known state briefly within timeout
                return {
                    'bbox': self.locked_bbox,
                    'confidence': 0.5,
                    'distance': self.locked_depth,
                    'horizontal_offset': 0.0,
                    'area': 0.0,
                    'target_id': self.target_id,
                    'stale': True
                }

        # If not currently locked, select new primary target
        if valid_candidates:
            # Rank candidates: proximity to center, then largest box area
            valid_candidates.sort(key=lambda c: (c['horizontal_offset'], -c['area']))
            selected = valid_candidates[0]

            self.target_id += 1
            self.is_locked = True
            self.locked_bbox = selected['bbox']
            self.locked_depth = selected['distance']
            self.last_seen_time = now
            selected['target_id'] = self.target_id
            return selected

        return None
