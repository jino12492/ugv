#!/usr/bin/env python3
import pytest
from limo_person_following.follow_controller import FollowController


def test_follow_controller_far_target():
    controller = FollowController(
        desired_distance_m=1.20,
        kp_linear=0.5,
        kp_angular=1.0,
        max_linear_vel=0.15,
        max_angular_vel=0.5
    )

    # Target is centered but far (2.5m > 1.2m)
    lin_v, ang_v = controller.compute_velocity(0.0, 2.5)
    assert lin_v > 0.0
    assert lin_v <= 0.15
    assert abs(ang_v) == 0.0


def test_follow_controller_too_close():
    controller = FollowController(desired_distance_m=1.20)
    # Target is closer than desired (0.8m < 1.2m) -> NO FORWARD, NO REVERSE IN V1
    lin_v, ang_v = controller.compute_velocity(0.0, 0.8)
    assert lin_v == 0.0


def test_follow_controller_angular_offset():
    controller = FollowController(
        desired_distance_m=1.20,
        kp_angular=1.0,
        center_deadband=0.05
    )
    # Target is to the right (+0.5 offset)
    lin_v, ang_v = controller.compute_velocity(0.5, 1.20)
    assert ang_v < 0.0  # Turn right
