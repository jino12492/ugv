# Copyright 2026 wlsgur0317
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
ROS 2 node: optional RGB person detector.

This node is OPTIONAL and independently launchable. It is never
required by, and must never block, the floor/terrain pipeline.

It does not open any camera device directly -- it only subscribes to
an already-published sensor_msgs/Image topic. When detection is
disabled (the default), the node still starts, publishes a DISABLED
diagnostic, and does not subscribe/publish detections.

IMPORTANT -- no 3D range/distance estimation: this node only produces
2D pixel-space bounding boxes (vision_msgs/Detection2DArray). It does
NOT estimate distance/range to detected people. Any future fusion of
these 2D detections with 2D LiDAR range data is NOT validated by this
package and must not be assumed to work without further testing on
real hardware.
"""

import time

from capstone_people.detector_backend import make_backend
from capstone_people.person_range import (
    estimate_person_position,
    PinholeIntrinsics,
    RangeConfig,
    RangeStatus,
)
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from vision_msgs.msg import (
    Detection2D,
    Detection2DArray,
    Detection3D,
    Detection3DArray,
    ObjectHypothesisWithPose,
)

try:
    from cv_bridge import CvBridge
    _CV_BRIDGE_IMPORT_ERROR = None
except Exception as exc:  # pragma: no cover - environment dependent
    CvBridge = None
    _CV_BRIDGE_IMPORT_ERROR = exc

DETECTIONS_TOPIC = '/perception/person/detections'
DIAGNOSTICS_TOPIC = '/perception/person/diagnostics'
DETECTIONS_3D_TOPIC = '/perception/person/detections_3d'
STALE_TIMEOUT_SEC = 2.0
DIAGNOSTICS_PERIOD_SEC = 1.0


class PersonDetectorNode(Node):

    def __init__(self):
        super().__init__('person_detector')

        self.declare_parameter('enable_person_detection', False)
        self.declare_parameter('image_topic', '/person_camera/image_raw')
        self.declare_parameter('backend', 'null')
        self.declare_parameter('weights_path', '')
        self.declare_parameter('score_threshold', 0.5)
        self.declare_parameter('input_qos', 'sensor')
        # --- optional RGB-D range estimation ---
        # OFF by default. Turning it on does not make the result trustworthy:
        # it stays RANGE_NOT_VALIDATED until it has been checked against
        # measured distances on real hardware.
        self.declare_parameter('enable_person_range', False)
        self.declare_parameter(
            'depth_topic', '/person_camera/depth/image_raw')
        self.declare_parameter(
            'depth_camera_info_topic', '/person_camera/depth/camera_info')
        self.declare_parameter('depth_qos', 'sensor')
        self.declare_parameter('range_patch_fraction', 0.4)
        self.declare_parameter('range_min_valid_pixels', 20)
        self.declare_parameter('range_max_depth_spread_m', 0.60)
        self.declare_parameter('range_min_depth_m', 0.20)
        self.declare_parameter('range_max_depth_m', 8.0)

        self.enabled = self.get_parameter(
            'enable_person_detection').get_parameter_value().bool_value
        self.image_topic = self.get_parameter(
            'image_topic').get_parameter_value().string_value
        backend_kind = self.get_parameter(
            'backend').get_parameter_value().string_value
        weights_path = self.get_parameter(
            'weights_path').get_parameter_value().string_value
        self.score_threshold = self.get_parameter(
            'score_threshold').get_parameter_value().double_value
        input_qos = self.get_parameter(
            'input_qos').get_parameter_value().string_value
        self.range_enabled = self.get_parameter(
            'enable_person_range').get_parameter_value().bool_value
        self.depth_topic = self.get_parameter(
            'depth_topic').get_parameter_value().string_value
        self.depth_info_topic = self.get_parameter(
            'depth_camera_info_topic').get_parameter_value().string_value
        depth_qos_name = self.get_parameter(
            'depth_qos').get_parameter_value().string_value
        self.range_config = RangeConfig(
            patch_fraction=self.get_parameter(
                'range_patch_fraction').get_parameter_value().double_value,
            min_valid_pixels=self.get_parameter(
                'range_min_valid_pixels').get_parameter_value().integer_value,
            max_depth_spread_m=self.get_parameter(
                'range_max_depth_spread_m').get_parameter_value().double_value,
            min_depth_m=self.get_parameter(
                'range_min_depth_m').get_parameter_value().double_value,
            max_depth_m=self.get_parameter(
                'range_max_depth_m').get_parameter_value().double_value,
        )

        self._frames_processed = 0
        self._depth_m = None
        self._depth_shape = None
        self._depth_intrinsics = None
        self._depth_frame_id = ''
        self._last_depth_wall_time = None
        self._last_range_status = 'NO_DETECTION'
        self._positions_last_frame = 0
        self._range_ever_succeeded = False
        self._depth_sub = None
        self._depth_info_sub = None
        self._detections_3d_pub = None
        self._last_image_shape = None
        self._last_image_stamp = None
        self._last_image_wall_time = None
        self._bridge = None
        self._backend = None
        self._image_sub = None

        self._detections_pub = self.create_publisher(
            Detection2DArray, DETECTIONS_TOPIC, 10)
        self._diagnostics_pub = self.create_publisher(
            DiagnosticArray, DIAGNOSTICS_TOPIC, 10)
        if self.range_enabled:
            self._detections_3d_pub = self.create_publisher(
                Detection3DArray, DETECTIONS_3D_TOPIC, 10)

        if not self.enabled:
            self.get_logger().info(
                'person_detection is DISABLED '
                '(enable_person_detection:=false). Node will stay '
                'alive, publish DISABLED diagnostics, and will NOT '
                'subscribe to any image topic or open any camera '
                'device.')
            self._backend_name = 'none'
            self._backend_validated = False
        else:
            if CvBridge is None:
                self.get_logger().error(
                    'cv_bridge could not be imported (%s); person '
                    'detection cannot run. Node will remain alive but '
                    'will only publish degraded diagnostics.' %
                    (_CV_BRIDGE_IMPORT_ERROR,))
                self._backend_name = 'none'
                self._backend_validated = False
            else:
                self._bridge = CvBridge()
                self._backend = make_backend(backend_kind, weights_path)
                self._backend_name = self._backend.name
                self._backend_validated = self._backend.is_validated

                qos = self._make_input_qos(input_qos)
                self._image_sub = self.create_subscription(
                    Image, self.image_topic, self._on_image, qos)
                self.get_logger().info(
                    "person_detection ENABLED: subscribing to '%s' "
                    "(qos=%s), backend='%s' (validated=%s)" % (
                        self.image_topic, input_qos, self._backend_name,
                        self._backend_validated))

                if self.range_enabled:
                    depth_qos = self._make_input_qos(depth_qos_name)
                    self._depth_sub = self.create_subscription(
                        Image, self.depth_topic, self._on_depth, depth_qos)
                    self._depth_info_sub = self.create_subscription(
                        CameraInfo, self.depth_info_topic,
                        self._on_depth_info, depth_qos)
                    self.get_logger().info(
                        "person RANGE enabled: depth='%s' info='%s'. The depth "
                        'stream MUST be aligned to the colour stream the '
                        'detections come from, and the result is '
                        'RANGE_NOT_VALIDATED until checked against measured '
                        'distances on real hardware.' % (
                            self.depth_topic, self.depth_info_topic))

        self._diag_timer = self.create_timer(
            DIAGNOSTICS_PERIOD_SEC, self._publish_diagnostics)

    @staticmethod
    def _make_input_qos(input_qos: str) -> QoSProfile:
        if input_qos == 'reliable':
            return QoSProfile(
                reliability=QoSReliabilityPolicy.RELIABLE,
                history=QoSHistoryPolicy.KEEP_LAST,
                depth=5,
            )
        # default: "sensor" -> BEST_EFFORT, depth 5
        return QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=5,
        )

    def _on_image(self, msg: Image) -> None:
        self._last_image_stamp = msg.header.stamp
        self._last_image_wall_time = time.monotonic()

        detections_msg = Detection2DArray()
        detections_msg.header = msg.header

        try:
            image_bgr = self._bridge.imgmsg_to_cv2(
                msg, desired_encoding='bgr8')
            self._last_image_shape = (msg.height, msg.width)
        except Exception as exc:
            self.get_logger().warning(
                'failed to convert image to cv2, publishing empty '
                'detections for this frame: %s' % (exc,))
            self._detections_pub.publish(detections_msg)
            return

        try:
            detections = self._backend.detect(image_bgr)
        except Exception as exc:
            self.get_logger().warning(
                'backend detect() raised, publishing empty detections '
                'for this frame: %s' % (exc,))
            detections = []

        self._backend_validated = self._backend.is_validated
        self._frames_processed += 1

        for det in detections:
            if det.score < self.score_threshold:
                continue
            d2d = Detection2D()
            d2d.header = msg.header
            d2d.bbox.center.position.x = det.x
            d2d.bbox.center.position.y = det.y
            d2d.bbox.size_x = det.w
            d2d.bbox.size_y = det.h

            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id = det.class_label
            hyp.hypothesis.score = det.score
            d2d.results.append(hyp)

            detections_msg.detections.append(d2d)

        # Always publish (possibly empty) for this frame's stamp --
        # never latch/re-publish a previous result, never a stale stamp.
        self._detections_pub.publish(detections_msg)

        if self.range_enabled and self._detections_3d_pub is not None:
            self._estimate_positions(msg, detections_msg)

    def _on_depth_info(self, msg: CameraInfo) -> None:
        """Cache the intrinsics of the depth stream."""
        if msg.p[0] > 1.0 and msg.p[5] > 1.0:
            fx, fy, cx, cy = msg.p[0], msg.p[5], msg.p[2], msg.p[6]
        else:
            fx, fy, cx, cy = msg.k[0], msg.k[4], msg.k[2], msg.k[5]
        intr = PinholeIntrinsics(
            fx=fx, fy=fy, cx=cx, cy=cy, width=msg.width, height=msg.height)
        if not intr.valid():
            self.get_logger().warning(
                'depth CameraInfo is unusable (fx=%.3f fy=%.3f %dx%d); '
                'refusing to invent a focal length' % (
                    fx, fy, msg.width, msg.height))
            return
        self._depth_intrinsics = intr

    def _on_depth(self, msg: Image) -> None:
        """Cache the latest depth frame, converted to metres exactly once."""
        self._last_depth_wall_time = time.monotonic()
        self._depth_frame_id = msg.header.frame_id
        try:
            raw = self._bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        except Exception as exc:
            self.get_logger().warning(
                'failed to convert depth image: %s' % (exc,))
            self._depth_m = None
            return

        # REP 118: uint16 depth is MILLIMETRES, float32 depth is METRES.
        # The scaling happens here and nowhere else.
        if msg.encoding in ('16UC1', 'mono16'):
            self._depth_m = raw.astype('float32') * 1e-3
        elif msg.encoding == '32FC1':
            self._depth_m = raw.astype('float32')
        else:
            self.get_logger().warning(
                "unsupported depth encoding '%s'; refusing to reinterpret it"
                % (msg.encoding,), throttle_duration_sec=5.0)
            self._depth_m = None
            return
        self._depth_shape = (msg.height, msg.width)

    def _depth_is_stale(self) -> bool:
        if self._last_depth_wall_time is None:
            return True
        return (time.monotonic() - self._last_depth_wall_time) > STALE_TIMEOUT_SEC

    def _estimate_positions(self, msg: Image, detections_msg) -> None:
        """Attach 3D positions to the current frame's detections."""
        out = Detection3DArray()
        out.header = msg.header

        if not detections_msg.detections:
            self._last_range_status = 'NO_DETECTION'
            self._positions_last_frame = 0
            self._detections_3d_pub.publish(out)
            return
        if self._depth_m is None:
            self._last_range_status = RangeStatus.NO_DEPTH_IMAGE
            self._positions_last_frame = 0
            self._detections_3d_pub.publish(out)
            return
        if self._depth_intrinsics is None:
            self._last_range_status = RangeStatus.NO_INTRINSICS
            self._positions_last_frame = 0
            self._detections_3d_pub.publish(out)
            return
        # Aligned depth must have the same geometry as the colour image the
        # boxes were found in. Different sizes means these are two different
        # streams and every projected position would be wrong.
        if (self._last_image_shape is not None
                and self._depth_shape is not None
                and self._last_image_shape != self._depth_shape):
            self.get_logger().warning(
                'colour image is %sx%s but depth is %sx%s; the depth stream is '
                'not aligned to the detections. Refusing to project.' % (
                    self._last_image_shape[1], self._last_image_shape[0],
                    self._depth_shape[1], self._depth_shape[0]),
                throttle_duration_sec=5.0)
            self._last_range_status = 'DEPTH_NOT_ALIGNED'
            self._positions_last_frame = 0
            self._detections_3d_pub.publish(out)
            return

        n_ok = 0
        last_status = 'NO_DETECTION'
        for d2d in detections_msg.detections:
            pos = estimate_person_position(
                self._depth_m,
                self._depth_intrinsics,
                d2d.bbox.center.position.x,
                d2d.bbox.center.position.y,
                d2d.bbox.size_x,
                d2d.bbox.size_y,
                self.range_config,
            )
            last_status = pos.status
            if not pos.valid:
                # A detection we could not range is published as 2D only.
                # It is never given a fabricated position.
                continue
            d3d = Detection3D()
            d3d.header = msg.header
            d3d.bbox.center.position.x = float(pos.x)
            d3d.bbox.center.position.y = float(pos.y)
            d3d.bbox.center.position.z = float(pos.z)
            d3d.bbox.center.orientation.w = 1.0
            if d2d.results:
                hyp = ObjectHypothesisWithPose()
                hyp.hypothesis.class_id = d2d.results[0].hypothesis.class_id
                hyp.hypothesis.score = d2d.results[0].hypothesis.score
                hyp.pose.pose.position.x = float(pos.x)
                hyp.pose.pose.position.y = float(pos.y)
                hyp.pose.pose.position.z = float(pos.z)
                hyp.pose.pose.orientation.w = 1.0
                d3d.results.append(hyp)
            out.detections.append(d3d)
            n_ok += 1
            self._range_ever_succeeded = True

        self._last_range_status = last_status
        self._positions_last_frame = n_ok
        self._detections_3d_pub.publish(out)

    def _input_is_stale(self) -> bool:
        if self._last_image_wall_time is None:
            return True
        return (time.monotonic() - self._last_image_wall_time) > STALE_TIMEOUT_SEC

    def _publish_diagnostics(self) -> None:
        diag_array = DiagnosticArray()
        diag_array.header.stamp = self.get_clock().now().to_msg()

        status = DiagnosticStatus()
        status.name = 'person_detector'
        status.hardware_id = 'capstone_people'

        stale = self._input_is_stale()
        validated = bool(self._backend_validated)

        values = [
            KeyValue(key='enabled', value=str(self.enabled)),
            KeyValue(key='backend', value=self._backend_name),
            KeyValue(key='detector_validated', value=str(validated)),
            KeyValue(key='input_stale', value=str(stale)),
            KeyValue(key='range_enabled', value=str(self.range_enabled)),
            KeyValue(
                key='range_validated',
                value=str(bool(self._range_ever_succeeded))),
            KeyValue(key='last_range_status', value=self._last_range_status),
            KeyValue(
                key='positions_last_frame',
                value=str(self._positions_last_frame)),
            KeyValue(key='depth_stale', value=str(self._depth_is_stale())),
            KeyValue(key='depth_frame_id', value=self._depth_frame_id),
            KeyValue(
                key='last_input_stamp',
                value=(
                    f'{self._last_image_stamp.sec}.'
                    f'{self._last_image_stamp.nanosec}'
                    if self._last_image_stamp is not None else 'none'
                ),
            ),
            KeyValue(
                key='frames_processed', value=str(self._frames_processed)),
        ]

        if not self.enabled:
            status.level = DiagnosticStatus.OK
            status.message = 'DISABLED'
        elif not validated:
            status.level = DiagnosticStatus.WARN
            status.message = 'DETECTOR_NOT_VALIDATED'
            values.append(
                KeyValue(key='marker', value='DETECTOR_NOT_VALIDATED'))
        elif stale:
            status.level = DiagnosticStatus.WARN
            status.message = 'INPUT_STALE'
        else:
            status.level = DiagnosticStatus.OK
            status.message = 'OK'

        status.values = values
        diag_array.status.append(status)
        self._diagnostics_pub.publish(diag_array)


def main(args=None):
    rclpy.init(args=args)
    node = PersonDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
