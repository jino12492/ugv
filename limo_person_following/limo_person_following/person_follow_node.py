#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, LaserScan
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import Twist
from std_msgs.msg import String, Float32, Int32
from cv_bridge import CvBridge

import cv2
import numpy as np
import time

from limo_person_following.person_detector import PersonDetector
from limo_person_following.target_tracker import TargetTracker
from limo_person_following.depth_estimator import DepthEstimator
from limo_person_following.follow_controller import FollowController
from limo_person_following.safety_supervisor import SafetySupervisor, SystemState
from limo_person_following.path_recorder import PathRecorder


class PersonFollowNode(Node):
    """
    Main ROS 2 Node for Agilex LIMO Pro Person Following System.
    """

    def __init__(self):
        super().__init__('person_follow_node')
        self.get_logger().info("Initializing LIMO Person Follower Node...")

        # Declare ROS 2 Parameters
        self.declare_parameters(
            namespace='',
            parameters=[
                ('desired_distance_m', 1.20),
                ('minimum_person_distance_m', 0.80),
                ('maximum_person_distance_m', 3.50),
                ('maximum_linear_velocity_mps', 0.15),
                ('maximum_angular_velocity_rps', 0.50),
                ('maximum_linear_acceleration_mps2', 0.20),
                ('maximum_angular_acceleration_rps2', 0.60),
                ('kp_linear', 0.50),
                ('kp_angular', 1.20),
                ('center_deadband_normalized', 0.08),
                ('distance_deadband_m', 0.12),
                ('person_confidence_threshold', 0.50),
                ('model_name', 'yolov8n.pt'),
                ('inference_device', 'cuda:0'),
                ('depth_filter_alpha', 0.30),
                ('lidar_front_angle_deg', 50.0),
                ('obstacle_stop_distance_m', 0.45),
                ('obstacle_slow_distance_m', 0.80),
                ('target_lost_timeout_sec', 0.50),
                ('sensor_timeout_sec', 0.50),
                ('dry_run', True),
                ('enable_motion', False),
                ('rgb_image_topic', '/camera/color/image_raw'),
                ('depth_image_topic', '/camera/depth/image_raw'),
                ('scan_topic', '/scan'),
                ('odom_topic', '/limo/odom'),
                ('debug_cmd_vel_topic', '/person_follow/debug_cmd_vel'),
                ('live_cmd_vel_topic', '/cmd_vel'),
                ('debug_image_topic', '/person_follow/debug_image'),
                ('state_topic', '/person_follow/state'),
                ('target_distance_topic', '/person_follow/target_distance'),
                ('target_error_topic', '/person_follow/target_horizontal_error'),
                ('target_id_topic', '/person_follow/target_id'),
                ('recorded_path_topic', '/person_follow/recorded_path'),
                ('path_recording_enabled', True),
                ('path_minimum_spacing_m', 0.10),
            ]
        )

        # Retrieve Parameters
        self.dry_run = self.get_parameter('dry_run').value
        self.enable_motion = self.get_parameter('enable_motion').value

        # Instantiate Sub-Modules
        self.bridge = CvBridge()
        self.detector = PersonDetector(
            model_name=self.get_parameter('model_name').value,
            confidence_threshold=self.get_parameter('person_confidence_threshold').value,
            device=self.get_parameter('inference_device').value
        )
        self.depth_estimator = DepthEstimator(
            alpha=self.get_parameter('depth_filter_alpha').value
        )
        self.tracker = TargetTracker(
            target_lost_timeout_sec=self.get_parameter('target_lost_timeout_sec').value
        )
        self.controller = FollowController(
            desired_distance_m=self.get_parameter('desired_distance_m').value,
            kp_linear=self.get_parameter('kp_linear').value,
            kp_angular=self.get_parameter('kp_angular').value,
            max_linear_vel=self.get_parameter('maximum_linear_velocity_mps').value,
            max_angular_vel=self.get_parameter('maximum_angular_velocity_rps').value,
            max_linear_accel=self.get_parameter('maximum_linear_acceleration_mps2').value,
            max_angular_accel=self.get_parameter('maximum_angular_acceleration_rps2').value,
            center_deadband=self.get_parameter('center_deadband_normalized').value,
            distance_deadband=self.get_parameter('distance_deadband_m').value
        )
        self.supervisor = SafetySupervisor(
            lidar_front_angle_deg=self.get_parameter('lidar_front_angle_deg').value,
            obstacle_stop_dist=self.get_parameter('obstacle_stop_distance_m').value,
            obstacle_slow_dist=self.get_parameter('obstacle_slow_distance_m').value,
            sensor_timeout_sec=self.get_parameter('sensor_timeout_sec').value
        )
        self.path_recorder = PathRecorder(
            enabled=self.get_parameter('path_recording_enabled').value,
            min_spacing_m=self.get_parameter('path_minimum_spacing_m').value
        )

        # Internal State Buffers
        self.latest_rgb = None
        self.latest_depth = None
        self.last_control_time = time.time()
        self.fps = 0.0

        # Subscriptions
        from rclpy.qos import qos_profile_sensor_data
        self.sub_rgb = self.create_subscription(
            Image, self.get_parameter('rgb_image_topic').value, self.rgb_callback, qos_profile_sensor_data
        )
        self.sub_depth = self.create_subscription(
            Image, self.get_parameter('depth_image_topic').value, self.depth_callback, qos_profile_sensor_data
        )
        self.sub_scan = self.create_subscription(
            LaserScan, self.get_parameter('scan_topic').value, self.scan_callback, qos_profile_sensor_data
        )
        self.sub_odom = self.create_subscription(
            Odometry, self.get_parameter('odom_topic').value, self.odom_callback, 10
        )

        # Publishers
        self.pub_debug_cmd_vel = self.create_publisher(
            Twist, self.get_parameter('debug_cmd_vel_topic').value, 10
        )
        self.pub_live_cmd_vel = self.create_publisher(
            Twist, self.get_parameter('live_cmd_vel_topic').value, 10
        )
        self.pub_debug_image = self.create_publisher(
            Image, self.get_parameter('debug_image_topic').value, 10
        )
        self.pub_state = self.create_publisher(
            String, self.get_parameter('state_topic').value, 10
        )
        self.pub_target_dist = self.create_publisher(
            Float32, self.get_parameter('target_distance_topic').value, 10
        )
        self.pub_target_err = self.create_publisher(
            Float32, self.get_parameter('target_error_topic').value, 10
        )
        self.pub_target_id = self.create_publisher(
            Int32, self.get_parameter('target_id_topic').value, 10
        )
        self.pub_path = self.create_publisher(
            Path, self.get_parameter('recorded_path_topic').value, 10
        )

        # Main Control Loop Timer (30 Hz)
        self.timer = self.create_timer(1.0 / 30.0, self.control_loop)
        self.get_logger().info(f"Node initialized. Mode: Dry-Run={self.dry_run}, Enable Motion={self.enable_motion}")

    def rgb_callback(self, msg: Image):
        try:
            self.latest_rgb = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f"RGB cv_bridge conversion error: {e}")

    def depth_callback(self, msg: Image):
        try:
            if msg.encoding in ['16UC1', 'mono16']:
                self.latest_depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding='16UC1')
            else:
                self.latest_depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding='32FC1')
        except Exception as e:
            self.get_logger().error(f"Depth cv_bridge conversion error: {e}")

    def scan_callback(self, msg: LaserScan):
        self.supervisor.process_laserscan(msg)

    def odom_callback(self, msg: Odometry):
        path_msg = self.path_recorder.process_odometry(msg)
        if path_msg is not None:
            self.pub_path.publish(path_msg)

    def control_loop(self):
        start_time = time.time()

        has_rgb = self.latest_rgb is not None
        has_depth = self.latest_depth is not None

        target_data = None
        raw_lin_v, raw_ang_v = 0.0, 0.0
        horizontal_error = 0.0

        if has_rgb and has_depth:
            # 1. Detection
            detections = self.detector.detect(self.latest_rgb)

            # 2. Tracking & Depth Estimation
            target_data = self.tracker.update(
                detections, self.depth_estimator, self.latest_depth, self.latest_rgb.shape
            )

            # 3. Controller Calculation
            if target_data is not None and not target_data.get('stale', False):
                dist = target_data['distance']
                bbox = target_data['bbox']
                box_cx = (bbox[0] + bbox[2]) / 2.0
                img_w = self.latest_rgb.shape[1]
                horizontal_error = (box_cx - (img_w / 2.0)) / (img_w / 2.0)

                raw_lin_v, raw_ang_v = self.controller.compute_velocity(horizontal_error, dist)

                # Publish target metrics
                self.pub_target_dist.publish(Float32(data=float(dist)))
                self.pub_target_err.publish(Float32(data=float(horizontal_error)))
                self.pub_target_id.publish(Int32(data=int(target_data.get('target_id', 0))))
            else:
                raw_lin_v, raw_ang_v = self.controller.reset_and_stop()

        # 4. Safety Supervision & Gate Authorization
        auth_lin_v, auth_ang_v, state, reason = self.supervisor.evaluate_safety(
            has_rgb, has_depth, target_data, (raw_lin_v, raw_ang_v)
        )

        # 5. Publish State Telemetry
        self.pub_state.publish(String(data=state))

        # 6. Publish Velocity Commands
        cmd = Twist()
        cmd.linear.x = float(auth_lin_v)
        cmd.angular.z = float(auth_ang_v)

        # Dry-run output ALWAYS receives command
        self.pub_debug_cmd_vel.publish(cmd)

        # Live output ONLY receives command if dry_run IS FALSE and enable_motion IS TRUE
        if not self.dry_run and self.enable_motion:
            self.pub_live_cmd_vel.publish(cmd)

        # 7. Render Debug Visual Feedback Image
        if has_rgb:
            self.render_debug_image(target_data, auth_lin_v, auth_ang_v, state, reason)

        # Measure loop rate
        loop_time = time.time() - start_time
        if loop_time > 0:
            self.fps = 0.9 * self.fps + 0.1 * (1.0 / max(0.001, loop_time))

    def render_debug_image(self, target_data, lin_v, ang_v, state, reason):
        canvas = self.latest_rgb.copy()

        # Draw Target Box
        if target_data is not None and 'bbox' in target_data:
            bbox = target_data['bbox']
            color = (0, 255, 0) if state == SystemState.FOLLOWING else (0, 165, 255)
            cv2.rectangle(canvas, (bbox[0], bbox[1]), (bbox[2], bbox[3]), color, 2)
            dist_str = f"Dist: {target_data.get('distance', 0.0):.2f}m"
            cv2.putText(canvas, f"ID {target_data.get('target_id', 0)} | {dist_str}",
                        (bbox[0], max(20, bbox[1] - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)

        # Draw Overlay Text Header
        overlay_lines = [
            f"State: {state}",
            f"Reason: {reason}",
            f"Cmd: Lin={lin_v:.2f}m/s, Ang={ang_v:.2f}rad/s",
            f"Mode: {'DRY-RUN' if self.dry_run else 'LIVE'} | FPS: {self.fps:.1f}"
        ]

        y_offset = 25
        for line in overlay_lines:
            cv2.putText(canvas, line, (10, y_offset), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 2)
            y_offset += 22

        try:
            debug_msg = self.bridge.cv2_to_imgmsg(canvas, encoding='bgr8')
            self.pub_debug_image.publish(debug_msg)
        except Exception as e:
            self.get_logger().error(f"Failed to publish debug image: {e}")

    def stop_robot(self):
        """Emergency stop helper sending zero velocities."""
        zero_cmd = Twist()
        for _ in range(5):
            self.pub_debug_cmd_vel.publish(zero_cmd)
            self.pub_live_cmd_vel.publish(zero_cmd)
            time.sleep(0.02)


def main(args=None):
    rclpy.init(args=args)
    node = PersonFollowNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("KeyboardInterrupt received. Stopping node...")
    finally:
        node.stop_robot()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
