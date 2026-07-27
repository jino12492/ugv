#!/usr/bin/env python3
import pytest
import numpy as np
from limo_person_following.depth_estimator import DepthEstimator


def test_depth_estimator_normal():
    estimator = DepthEstimator(alpha=0.5)
    # Create 480x640 depth image (in mm, 1500mm = 1.5m)
    depth_img = np.full((480, 640), 1500, dtype=np.uint16)
    bbox = [200, 100, 400, 400]

    dist, ratio = estimator.estimate_depth(depth_img, bbox)
    assert dist is not None
    assert abs(dist - 1.5) < 0.05
    assert ratio > 0.8


def test_depth_estimator_nan_and_zeros():
    estimator = DepthEstimator()
    depth_img = np.zeros((480, 640), dtype=np.uint16)
    bbox = [100, 100, 300, 300]

    dist, ratio = estimator.estimate_depth(depth_img, bbox)
    assert dist is None
    assert ratio == 0.0


def test_depth_estimator_outliers():
    estimator = DepthEstimator(alpha=1.0)
    depth_img = np.full((480, 640), 2000, dtype=np.uint16)
    # Inject noise outside valid range (0mm, 10000mm)
    depth_img[100:200, 100:200] = 0
    depth_img[200:250, 200:250] = 10000

    bbox = [100, 50, 500, 450]
    dist, ratio = estimator.estimate_depth(depth_img, bbox)
    assert dist is not None
    assert abs(dist - 2.0) < 0.1
