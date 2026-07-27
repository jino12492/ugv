#!/usr/bin/env python3
import time
import math
import numpy as np


class SystemState:
    INIT = "INIT"
    WAITING_FOR_SENSORS = "WAITING_FOR_SENSORS"
    SEARCHING = "SEARCHING"
    TARGET_LOCKED = "TARGET_LOCKED"
    FOLLOWING = "FOLLOWING"
    TARGET_LOST = "TARGET_LOST"
    OBSTACLE_STOP = "OBSTACLE_STOP"
    SENSOR_ERROR = "SENSOR_ERROR"
    EMERGENCY_STOP = "EMERGENCY_STOP"


class SafetySupervisor:
    """
    Supervises system health, evaluates 2D LiDAR collision hazards,
    maintains finite state machine transitions, and owns final velocity publishing.
    """

    def __init__(self,
                 lidar_front_angle_deg: float = 50.0,
                 obstacle_stop_dist: float = 0.45,
                 obstacle_slow_dist: float = 0.80,
                 sensor_timeout_sec: float = 0.50):
        self.lidar_front_angle_deg = lidar_front_angle_deg
        self.obstacle_stop_dist = obstacle_stop_dist
        self.obstacle_slow_dist = obstacle_slow_dist
        self.sensor_timeout_sec = sensor_timeout_sec

        self.current_state = SystemState.INIT
        self.stop_reason = "System Initializing"

        self.last_laser_scan = None
        self.last_scan_time = 0.0
        self.min_front_obstacle_dist = float('inf')

        self.emergency_stop_triggered = False

    def process_laserscan(self, scan_msg):
        """
        Process incoming LaserScan message and compute minimum obstacle distance in front sector.
        """
        if scan_msg is None or not hasattr(scan_msg, 'ranges') or len(scan_msg.ranges) == 0:
            self.min_front_obstacle_dist = 0.0
            return

        self.last_scan_time = time.time()
        self.last_laser_scan = scan_msg

        angle_min = scan_msg.angle_min
        angle_increment = scan_msg.angle_increment
        half_front_rad = math.radians(self.lidar_front_angle_deg / 2.0)

        front_ranges = []
        for i, r in enumerate(scan_msg.ranges):
            angle = angle_min + i * angle_increment
            # Normalize angle to [-pi, pi]
            angle = math.atan2(math.sin(angle), math.cos(angle))

            if abs(angle) <= half_front_rad:
                if math.isfinite(r) and scan_msg.range_min <= r <= scan_msg.range_max and r > 0.05:
                    front_ranges.append(r)

        if front_ranges:
            # Use 5th percentile to prevent single noise point triggering false stop
            self.min_front_obstacle_dist = float(np.percentile(front_ranges, 5))
        else:
            self.min_front_obstacle_dist = float('inf')

    def evaluate_safety(self, has_rgb: bool, has_depth: bool, target_data: dict, controller_v: tuple):
        """
        Evaluate safety conditions and return final authorized velocity tuple (linear, angular).

        Returns:
            (authorized_linear_v, authorized_angular_v, current_state, stop_reason)
        """
        now = time.time()

        # 1. Emergency Stop Check
        if self.emergency_stop_triggered:
            self.current_state = SystemState.EMERGENCY_STOP
            self.stop_reason = "Emergency Stop Switch Triggered"
            return 0.0, 0.0, self.current_state, self.stop_reason

        # 2. Sensor Connectivity & Timeout Check
        if not has_rgb or not has_depth:
            self.current_state = SystemState.WAITING_FOR_SENSORS
            self.stop_reason = "Waiting for Camera RGB/Depth streams"
            return 0.0, 0.0, self.current_state, self.stop_reason

        if self.last_scan_time > 0.0 and (now - self.last_scan_time > self.sensor_timeout_sec):
            self.current_state = SystemState.SENSOR_ERROR
            self.stop_reason = "LiDAR Scan Stream Timeout"
            return 0.0, 0.0, self.current_state, self.stop_reason

        # 3. Obstacle Hazard Check
        if self.min_front_obstacle_dist < self.obstacle_stop_dist:
            self.current_state = SystemState.OBSTACLE_STOP
            self.stop_reason = f"Front Obstacle Detected at {self.min_front_obstacle_dist:.2f}m (< {self.obstacle_stop_dist:.2f}m)"
            return 0.0, 0.0, self.current_state, self.stop_reason

        # 4. Target Status Check
        if target_data is None:
            self.current_state = SystemState.TARGET_LOST
            self.stop_reason = "No target person detected in frame"
            return 0.0, 0.0, self.current_state, self.stop_reason

        if target_data.get('stale', False):
            self.current_state = SystemState.TARGET_LOST
            self.stop_reason = "Target person temporarily lost"
            return 0.0, 0.0, self.current_state, self.stop_reason

        # 5. Normal Following
        lin_v, ang_v = controller_v

        # Slow down linear velocity if obstacle is in warning zone
        if self.obstacle_stop_dist <= self.min_front_obstacle_dist < self.obstacle_slow_dist:
            slow_factor = (self.min_front_obstacle_dist - self.obstacle_stop_dist) / (self.obstacle_slow_dist - self.obstacle_stop_dist)
            lin_v *= max(0.0, slow_factor)

        self.current_state = SystemState.FOLLOWING
        self.stop_reason = "Normal Person Following"
        return lin_v, ang_v, self.current_state, self.stop_reason

    def trigger_emergency_stop(self):
        """Trigger emergency stop."""
        self.emergency_stop_triggered = True
