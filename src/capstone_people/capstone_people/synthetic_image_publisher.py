# Copyright 2026 rescue-ugv-project
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
Deterministic synthetic RGB frames for the person-detection INTERFACE.

Scope, stated plainly: this exists so the plumbing around the detector can be
exercised without a camera -- subscription QoS, header propagation, the shape
of the published Detection2DArray, and the diagnostics. It is a synthetic
colour pattern, NOT a person, and it can never validate that any detector
actually detects people. A run driven by this publisher stays
DETECTOR_NOT_VALIDATED.
"""

import sys

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import Image


class SyntheticImagePublisher(Node):
    """Publishes a fixed, seeded BGR8/RGB8 pattern at a steady rate."""

    def __init__(self):
        """Declare parameters and start the publish timer."""
        super().__init__('synthetic_image_publisher')

        self.declare_parameter('image_topic', '/person_camera/image_raw')
        self.declare_parameter('width', 160)
        self.declare_parameter('height', 120)
        self.declare_parameter('rate_hz', 10.0)
        self.declare_parameter('encoding', 'bgr8')
        self.declare_parameter('frame_id', 'person_camera_optical_frame')
        self.declare_parameter('seed', 20260908)
        self.declare_parameter('frames', 0)

        topic = self.get_parameter('image_topic').value
        self._width = int(self.get_parameter('width').value)
        self._height = int(self.get_parameter('height').value)
        self._encoding = self.get_parameter('encoding').value
        self._frame_id = self.get_parameter('frame_id').value
        self._frames_limit = int(self.get_parameter('frames').value)
        rate = float(self.get_parameter('rate_hz').value)
        seed = int(self.get_parameter('seed').value)

        if self._encoding not in ('bgr8', 'rgb8', 'mono8'):
            self.get_logger().error(
                f'encoding {self._encoding!r} must be bgr8, rgb8 or mono8')
            raise SystemExit(2)

        channels = 1 if self._encoding == 'mono8' else 3
        rng = np.random.default_rng(seed)
        # A fixed gradient plus fixed noise: identical every run, so a test can
        # assert on message plumbing without any tolerance for randomness.
        ramp = np.linspace(0, 255, self._width, dtype=np.float64)
        frame = np.tile(ramp, (self._height, 1))
        frame = np.stack([frame] * channels, axis=-1) if channels > 1 \
            else frame[..., None]
        frame += rng.integers(0, 16, size=frame.shape)
        self._buffer = np.clip(frame, 0, 255).astype(np.uint8)
        self._step = self._width * channels

        qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=5,
        )
        self._pub = self.create_publisher(Image, topic, qos)
        self._count = 0
        self._timer = self.create_timer(1.0 / max(rate, 0.1), self._tick)

        self.get_logger().info(
            f'synthetic RGB pattern -> {topic} '
            f'({self._width}x{self._height} {self._encoding} @ {rate} Hz). '
            'This is NOT a person; it cannot validate any detector.')

    def _tick(self):
        """Publish one frame."""
        msg = Image()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._frame_id
        msg.width = self._width
        msg.height = self._height
        msg.encoding = self._encoding
        msg.is_bigendian = 0
        msg.step = self._step
        msg.data = self._buffer.tobytes()
        self._pub.publish(msg)

        self._count += 1
        if self._frames_limit > 0 and self._count >= self._frames_limit:
            self.get_logger().info(f'published {self._count} frames; stopping')
            self._timer.cancel()
            rclpy.shutdown()


def main(args=None):
    """Entry point."""
    rclpy.init(args=args)
    try:
        node = SyntheticImagePublisher()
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
