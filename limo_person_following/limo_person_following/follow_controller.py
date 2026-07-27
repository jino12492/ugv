#!/usr/bin/env python3
import time
import math


class FollowController:
    """
    Proportional follow controller converting target displacement and distance errors
    into clamped linear and angular velocity commands (`geometry_msgs/Twist`).
    """

    def __init__(self,
                 desired_distance_m: float = 1.20,
                 kp_linear: float = 0.50,
                 kp_angular: float = 1.20,
                 max_linear_vel: float = 0.15,
                 max_angular_vel: float = 0.50,
                 max_linear_accel: float = 0.20,
                 max_angular_accel: float = 0.60,
                 center_deadband: float = 0.08,
                 distance_deadband: float = 0.12):
        self.desired_distance_m = desired_distance_m
        self.kp_linear = kp_linear
        self.kp_angular = kp_angular
        self.max_linear_vel = max_linear_vel
        self.max_angular_vel = max_angular_vel
        self.max_linear_accel = max_linear_accel
        self.max_angular_accel = max_angular_accel
        self.center_deadband = center_deadband
        self.distance_deadband = distance_deadband

        self.last_linear_v = 0.0
        self.last_angular_v = 0.0
        self.last_time = time.time()

    def compute_velocity(self, horizontal_error: float, distance_m: float):
        """
        Compute safe linear and angular velocity.

        Args:
            horizontal_error: Normalized offset [-1.0, 1.0] (0 = centered).
            distance_m: Filtered target distance in meters.

        Returns:
            (linear_velocity, angular_velocity) in m/s and rad/s.
        """
        now = time.time()
        dt = max(0.01, min(0.20, now - self.last_time))
        self.last_time = now

        if distance_m is None or distance_m <= 0.0:
            return self.reset_and_stop()

        # 1. Angular Velocity Calculation (P-Control)
        if abs(horizontal_error) < self.center_deadband:
            raw_angular_v = 0.0
        else:
            raw_angular_v = -self.kp_angular * horizontal_error

        # 2. Linear Velocity Calculation (P-Control)
        distance_error = distance_m - self.desired_distance_m
        if abs(distance_error) < self.distance_deadband or distance_error <= 0.0:
            # Target is at goal or closer than goal -> DO NOT FORWARD, NO REVERSE IN V1
            raw_linear_v = 0.0
        else:
            raw_linear_v = self.kp_linear * distance_error

        # 3. Slow down linear velocity if horizontal heading error is large
        heading_penalty = max(0.20, 1.0 - abs(horizontal_error))
        raw_linear_v *= heading_penalty

        # 4. Enforce Hard Speed Clamps
        clamped_linear_v = max(0.0, min(self.max_linear_vel, raw_linear_v))
        clamped_angular_v = max(-self.max_angular_vel, min(self.max_angular_vel, raw_angular_v))

        # 5. Enforce Acceleration Limits
        max_lin_step = self.max_linear_accel * dt
        max_ang_step = self.max_angular_accel * dt

        lin_v = self.last_linear_v + max(-max_lin_step, min(max_lin_step, clamped_linear_v - self.last_linear_v))
        ang_v = self.last_angular_v + max(-max_ang_step, min(max_ang_step, clamped_angular_v - self.last_angular_v))

        self.last_linear_v = lin_v
        self.last_angular_v = ang_v

        return lin_v, ang_v

    def reset_and_stop(self):
        """Immediately reset internal velocity state to zero."""
        self.last_linear_v = 0.0
        self.last_angular_v = 0.0
        self.last_time = time.time()
        return 0.0, 0.0
