#!/usr/bin/env python3
# Copyright 2026 rescue-ugv-project
# SPDX-License-Identifier: Apache-2.0
"""Deterministic synthetic RGB-D floor scene for laptop-only development.

Publishes a Depth Image + the matching CameraInfo + the TF chain, by ray-casting
a known analytic terrain from the camera pose. Nothing here is a pre-baked
answer map: the terrain is rendered into a depth image and must travel through
the real projection / TF / mapping / analysis code to come back out again.

The camera mount transform is NOT reimplemented here. It is looked up from TF,
which the C++ ``camera_mount_tf`` node publishes, so the synthetic generator and
the mapper can never drift apart on the 30-degrees-down convention.

SYNTHETIC ASSUMPTION, not a claim about the real robot: base_link is placed on
the floor plane (z = 0) so the analytic ground truth is trivially readable.
The real LIMO Pro base_link origin must be taken from URDF/TF instead.
"""

import math
import sys

import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from geometry_msgs.msg import TransformStamped
from std_msgs.msg import Header
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformListener, TransformBroadcaster

SCENES = ('flat', 'ramp', 'step_up', 'drop_off', 'post', 'occluded')


def terrain_height(scene, x, y, params=None):
    """Ground-truth terrain height in metres, in the odom frame.

    ``x``/``y`` are numpy arrays. Returns an array of the same shape.
    ``params`` overrides the feature sizes so the pipeline's detection limits
    can be MEASURED instead of assumed.
    """
    p = params or {}
    h = np.zeros_like(x)
    if scene == 'flat':
        pass
    elif scene == 'ramp':
        # Ramp starting 0.45 m in front of the robot.
        h = np.tan(math.radians(p.get('ramp_slope_deg', 15.0))) * \
            np.maximum(0.0, x - 0.45)
    elif scene == 'step_up':
        h = np.where(x > 0.55, p.get('step_height_m', 0.06), 0.0)
    elif scene == 'drop_off':
        h = np.where(x > 0.55, -p.get('drop_depth_m', 0.10), 0.0)
    elif scene == 'post':
        half = p.get('post_width_m', 0.06) / 2.0
        h = np.where((np.abs(x - 0.55) < half) & (np.abs(y) < half),
                     p.get('post_height_m', 0.12), 0.0)
    elif scene == 'occluded':
        # A wall that hides the floor behind it: the shadow must come out as
        # UNKNOWN, never as flat ground.
        h = np.where((np.abs(x - 0.50) < 0.03) & (np.abs(y) < 0.20), 0.25, 0.0)
    else:
        raise ValueError(f'unknown scene {scene!r}')
    return h


def quat_to_matrix(x, y, z, w):
    """Rotation matrix from a quaternion, without pulling in tf_transformations."""
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n == 0.0:
        return np.eye(3)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (x * w + y * z), 1 - 2 * (x * x + y * y)],
    ])


def render_depth(scene, width, height, fx, fy, cx, cy, cam_pos, cam_rot,
                 t_min, t_max, steps, rng, noise_std, hole_fraction,
                 scene_params=None):
    """Ray-cast the terrain and return an optical-axis Z-depth image (metres).

    Invalid pixels are returned as 0.0, matching the REP-118 "no measurement"
    convention for both supported encodings.
    """
    u = np.arange(width, dtype=np.float64)
    v = np.arange(height, dtype=np.float64)
    uu, vv = np.meshgrid(u, v)

    # Optical-frame ray directions parameterised by Z-depth t:
    #   p_optical(t) = t * (X, Y, 1)
    ray_x = (uu - cx) / fx
    ray_y = (vv - cy) / fy
    ray_o = np.stack([ray_x, ray_y, np.ones_like(ray_x)], axis=-1)   # H x W x 3

    # Into the world frame. cam_rot maps optical -> world.
    ray_w = ray_o @ cam_rot.T                                        # H x W x 3

    def surface_gap(t_arr):
        """Signed height of the ray above the terrain at Z-depth ``t_arr``."""
        p = cam_pos[None, None, :] + ray_w * t_arr[..., None]
        return p[..., 2] - terrain_height(
            scene, p[..., 0], p[..., 1], scene_params)

    ts = np.linspace(t_min, t_max, steps)
    hit = np.zeros((height, width), dtype=bool)
    t_lo = np.zeros((height, width), dtype=np.float64)
    t_hi = np.zeros((height, width), dtype=np.float64)
    prev_f = None
    prev_t = None

    for t in ts:
        f = surface_gap(np.full((height, width), t))
        if prev_f is not None:
            # First crossing from above the surface to below it.
            cross = (~hit) & (prev_f > 0.0) & (f <= 0.0)
            if np.any(cross):
                t_lo[cross] = prev_t
                t_hi[cross] = t
                hit[cross] = True
        prev_f = f
        prev_t = t

    # Bisect inside the bracket instead of interpolating across it. Linear
    # interpolation is invalid at a height discontinuity: it invents points
    # floating in mid-air and smears a vertical face into a gentle ramp, which
    # would make a step test pass for the wrong reason. Bisection converges to
    # the true first intersection, so a vertical face comes back as points ON
    # the face, exactly like a real depth camera sees it.
    lo = t_lo.copy()
    hi = t_hi.copy()
    for _ in range(30):
        mid = 0.5 * (lo + hi)
        above = surface_gap(mid) > 0.0
        lo = np.where(above, mid, lo)
        hi = np.where(above, hi, mid)
    depth = 0.5 * (lo + hi)

    depth[~hit] = 0.0
    if noise_std > 0.0:
        noise = rng.normal(0.0, noise_std, size=depth.shape)
        depth[hit] += noise[hit]
        depth[depth < 0.0] = 0.0
    if hole_fraction > 0.0:
        holes = rng.random(depth.shape) < hole_fraction
        depth[holes] = 0.0
    return depth


class SyntheticScenePublisher(Node):
    """Publishes depth + camera_info + TF for one deterministic scene."""

    def __init__(self):
        super().__init__('synthetic_scene_publisher')

        self.scene = self.declare_parameter('scene', 'flat').value
        self.width = int(self.declare_parameter('width', 160).value)
        self.height = int(self.declare_parameter('height', 120).value)
        self.hfov_deg = float(self.declare_parameter('hfov_deg', 60.0).value)
        self.encoding = self.declare_parameter('depth_encoding', '32FC1').value
        self.rate_hz = float(self.declare_parameter('rate_hz', 10.0).value)
        self.noise_std = float(self.declare_parameter('depth_noise_std_m', 0.0).value)
        self.hole_fraction = float(self.declare_parameter('hole_fraction', 0.0).value)
        self.seed = int(self.declare_parameter('seed', 20260908).value)
        self.frames_limit = int(self.declare_parameter('frames', 0).value)
        # Also publish the same scene as a PointCloud2, so the mapper's
        # input_mode=pointcloud path can be exercised without a driver.
        self.publish_pointcloud = bool(
            self.declare_parameter('publish_pointcloud', False).value)
        # Feature sizes, so the pipeline's detection limits can be measured
        # rather than assumed.
        self.scene_params = {
            'step_height_m': float(
                self.declare_parameter('step_height_m', 0.06).value),
            'ramp_slope_deg': float(
                self.declare_parameter('ramp_slope_deg', 15.0).value),
            'drop_depth_m': float(
                self.declare_parameter('drop_depth_m', 0.10).value),
            'post_height_m': float(
                self.declare_parameter('post_height_m', 0.12).value),
            'post_width_m': float(
                self.declare_parameter('post_width_m', 0.06).value),
        }
        # Topic names are parameters so two instances can stand in for two
        # physical cameras without colliding.
        self.depth_topic = self.declare_parameter(
            'depth_topic', '/camera/depth/image_raw').value
        self.camera_info_topic = self.declare_parameter(
            'camera_info_topic', '/camera/depth/camera_info').value
        self.pointcloud_topic = self.declare_parameter(
            'pointcloud_topic', '/camera/depth/points').value
        # Exactly ONE instance may publish odom -> base_link. Two
        # publishers on one TF edge corrupts the tree, and it is the same
        # mistake on a real robot as it is here.
        self.publish_odom_tf = bool(
            self.declare_parameter('publish_odom_tf', True).value)

        self.odom_frame = self.declare_parameter('odom_frame', 'odom').value
        self.base_frame = self.declare_parameter('base_frame', 'base_link').value
        self.optical_frame = self.declare_parameter(
            'optical_frame', 'floor_camera_depth_optical_frame').value
        # The frame whose TF pose the scene is RENDERED from. It defaults
        # to optical_frame, the frame stamped on the published messages.
        # Setting them to two different frames models a MOUNT MEASUREMENT
        # ERROR: the camera physically is where render_frame says, but the
        # consumer is told it is where optical_frame says. Keeping them
        # equal (the default) means no injected error.
        self.render_frame = self.declare_parameter(
            'render_frame', '').value or self.optical_frame

        # Fake odometry. Allowed ONLY here, in the synthetic demo.
        self.motion = self.declare_parameter('motion', 'static').value
        self.speed = float(self.declare_parameter('forward_speed_mps', 0.0).value)

        self.t_max = float(self.declare_parameter('max_render_range_m', 4.0).value)
        self.render_steps = int(self.declare_parameter('render_steps', 400).value)

        if self.scene not in SCENES:
            self.get_logger().error(
                f'scene {self.scene!r} is not one of {SCENES}; refusing to guess')
            raise SystemExit(2)
        if self.encoding not in ('32FC1', '16UC1'):
            self.get_logger().error(
                f'depth_encoding {self.encoding!r} must be 32FC1 or 16UC1')
            raise SystemExit(2)

        # Pinhole intrinsics derived from the requested horizontal FOV.
        self.fx = (self.width / 2.0) / math.tan(math.radians(self.hfov_deg) / 2.0)
        self.fy = self.fx
        self.cx = (self.width - 1) / 2.0
        self.cy = (self.height - 1) / 2.0

        self.rng = np.random.default_rng(self.seed)

        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST, depth=5)
        self.depth_pub = self.create_publisher(
            Image, self.depth_topic, sensor_qos)
        self.info_pub = self.create_publisher(
            CameraInfo, self.camera_info_topic, 10)
        # Matches the vendored astra driver, which publishes its clouds
        # with rclcpp::SensorDataQoS() (BEST_EFFORT).
        self.cloud_pub = self.create_publisher(
            PointCloud2, self.pointcloud_topic, sensor_qos)

        self.tf_broadcaster = TransformBroadcaster(self)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.frame_count = 0
        self.start_time = None
        self.warned_no_tf = False
        self.timer = self.create_timer(1.0 / max(self.rate_hz, 0.1), self.tick)

        self.get_logger().info(
            f"scene='{self.scene}' {self.width}x{self.height} enc={self.encoding} "
            f'fx={self.fx:.2f} seed={self.seed} noise={self.noise_std} '
            f'holes={self.hole_fraction} motion={self.motion} '
            f'render_frame={self.render_frame}')

    def base_pose(self, elapsed):
        """Fake odom -> base_link. base_link is on the floor by construction."""
        if self.motion == 'forward':
            return np.array([self.speed * elapsed, 0.0, 0.0])
        return np.array([0.0, 0.0, 0.0])

    def tick(self):
        stamp = self.get_clock().now()
        if self.start_time is None:
            self.start_time = stamp
        elapsed = (stamp - self.start_time).nanoseconds * 1e-9
        pos = self.base_pose(elapsed)

        # 1) fake odometry TF, stamped at the measurement time
        if self.publish_odom_tf:
            tf = TransformStamped()
            tf.header.stamp = stamp.to_msg()
            tf.header.frame_id = self.odom_frame
            tf.child_frame_id = self.base_frame
            tf.transform.translation.x = float(pos[0])
            tf.transform.translation.y = float(pos[1])
            tf.transform.translation.z = float(pos[2])
            tf.transform.rotation.w = 1.0
            self.tf_broadcaster.sendTransform(tf)

        # 2) the mount transform comes from the C++ node via TF, never from a
        #    second implementation of the same geometry here.
        try:
            mount = self.tf_buffer.lookup_transform(
                self.base_frame, self.render_frame, rclpy.time.Time())
        except Exception as exc:   # noqa: BLE001 - tf2 raises several types
            # Throttled, not latched: a mount TF that never arrives must stay
            # visible instead of being reported once and then going quiet.
            self.get_logger().warn(
                f'waiting for TF {self.base_frame} -> {self.render_frame}: {exc}',
                throttle_duration_sec=5.0)
            self.warned_no_tf = True
            return
        if self.warned_no_tf:
            self.get_logger().info(
                f'TF {self.base_frame} -> {self.render_frame} is now available')
            self.warned_no_tf = False

        q = mount.transform.rotation
        r_base_opt = quat_to_matrix(q.x, q.y, q.z, q.w)
        t_base_opt = np.array([
            mount.transform.translation.x,
            mount.transform.translation.y,
            mount.transform.translation.z])

        cam_rot = r_base_opt              # base has identity rotation in odom here
        cam_pos = pos + t_base_opt

        depth = render_depth(
            self.scene, self.width, self.height, self.fx, self.fy, self.cx, self.cy,
            cam_pos, cam_rot, 0.05, self.t_max, self.render_steps,
            self.rng, self.noise_std, self.hole_fraction, self.scene_params)

        self.publish_camera_info(stamp)
        self.publish_depth(stamp, depth)
        if self.publish_pointcloud:
            self.publish_points(stamp, depth)

        self.frame_count += 1
        if self.frames_limit > 0 and self.frame_count >= self.frames_limit:
            self.get_logger().info(f'published {self.frame_count} frames; shutting down')
            self.timer.cancel()
            rclpy.shutdown()

    def publish_points(self, stamp, depth):
        """Project the same depth image into an optical-frame PointCloud2.

        Deliberately derived from the SAME depth buffer as the Image message,
        so a disagreement between the mapper's depth path and its pointcloud
        path shows up as a difference in the resulting map, not as a
        difference in the input.
        """
        u = np.arange(self.width, dtype=np.float64)
        v = np.arange(self.height, dtype=np.float64)
        uu, vv = np.meshgrid(u, v)
        valid = depth > 0.0
        z = depth[valid]
        x = (uu[valid] - self.cx) * z / self.fx
        y = (vv[valid] - self.cy) * z / self.fy
        pts = np.stack([x, y, z], axis=-1).astype(np.float32)

        header = Header()
        header.stamp = stamp.to_msg()
        header.frame_id = self.optical_frame
        self.cloud_pub.publish(point_cloud2.create_cloud_xyz32(header, pts))

    def publish_camera_info(self, stamp):
        info = CameraInfo()
        info.header.stamp = stamp.to_msg()
        info.header.frame_id = self.optical_frame
        info.width = self.width
        info.height = self.height
        info.distortion_model = 'plumb_bob'
        info.d = [0.0] * 5
        info.k = [self.fx, 0.0, self.cx, 0.0, self.fy, self.cy, 0.0, 0.0, 1.0]
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info.p = [self.fx, 0.0, self.cx, 0.0,
                  0.0, self.fy, self.cy, 0.0,
                  0.0, 0.0, 1.0, 0.0]
        self.info_pub.publish(info)

    def publish_depth(self, stamp, depth):
        msg = Image()
        msg.header.stamp = stamp.to_msg()
        msg.header.frame_id = self.optical_frame
        msg.width = self.width
        msg.height = self.height
        msg.is_bigendian = 0
        msg.encoding = self.encoding
        if self.encoding == '32FC1':
            buf = depth.astype(np.float32)
            msg.step = self.width * 4
        else:
            # REP-118 uint16 depth is in MILLIMETRES; 0 stays "no measurement".
            buf = np.round(depth * 1000.0).astype(np.uint16)
            msg.step = self.width * 2
        msg.data = buf.tobytes()
        self.depth_pub.publish(msg)


def main():
    rclpy.init(args=sys.argv)
    try:
        node = SyntheticScenePublisher()
    except SystemExit as exc:
        rclpy.shutdown()
        return int(exc.code or 0)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
