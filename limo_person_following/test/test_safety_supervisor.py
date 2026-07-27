#!/usr/bin/env python3
import pytest
from limo_person_following.safety_supervisor import SafetySupervisor, SystemState


class DummyScan:
    def __init__(self, ranges, angle_min=-0.5, angle_max=0.5, angle_inc=0.01, rmin=0.1, rmax=10.0):
        self.ranges = ranges
        self.angle_min = angle_min
        self.angle_max = angle_max
        self.angle_increment = angle_inc
        self.range_min = rmin
        self.range_max = rmax


def test_safety_supervisor_obstacle_stop():
    supervisor = SafetySupervisor(obstacle_stop_dist=0.45)
    # Laser scan with obstacle at 0.30m in front
    ranges = [0.30] * 100
    scan = DummyScan(ranges)

    supervisor.process_laserscan(scan)
    lin_v, ang_v, state, reason = supervisor.evaluate_safety(
        has_rgb=True,
        has_depth=True,
        target_data={'distance': 1.5, 'bbox': [10, 10, 50, 50]},
        controller_v=(0.15, 0.0)
    )

    assert state == SystemState.OBSTACLE_STOP
    assert lin_v == 0.0
    assert ang_v == 0.0


def test_safety_supervisor_target_lost():
    supervisor = SafetySupervisor()
    lin_v, ang_v, state, reason = supervisor.evaluate_safety(
        has_rgb=True,
        has_depth=True,
        target_data=None,
        controller_v=(0.15, 0.0)
    )

    assert state == SystemState.TARGET_LOST
    assert lin_v == 0.0
    assert ang_v == 0.0
