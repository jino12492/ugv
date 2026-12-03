#!/usr/bin/env python3
"""RGB-D 카메라로 사람을 찾아 위치를 내는 노드 (PRD 2.1 의 limo_perception 실제 구현).

  입력  /camera/color/image_raw, /camera/depth/image_raw(32FC1, m), /camera/color/camera_info
  출력  /m1/person_target (PointStamped, base_link 기준 x=앞, y=왼쪽)
        /m1/status        (String: TRACKING / LOST)
        /m1/person_debug  (Image, 검출 상자를 그린 영상. 발표·디버깅용)

검출기
  detector:=yolo  YOLO11n ONNX 를 OpenCV DNN 으로 돌린다(사람 클래스만). model_path 필요.
  detector:=hog   OpenCV 에 들어 있는 HOG 보행자 검출기. 모델 파일이 없어도 되지만 덜 정확하다.

거리는 상자 가운데 영역 깊이값의 중앙값(0, NaN, Inf 제외)이다.
여러 명이 잡히면 직전에 따라가던 사람과 가장 가까운 사람을 고른다.
"""
import math
import os

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String


class PersonPerceptionRGBD(Node):
    def __init__(self):
        super().__init__('person_perception_rgbd')
        p = self.declare_parameter
        p('detector', 'yolo')
        p('model_path', os.path.join(os.path.dirname(os.path.abspath(__file__)).split('/install/')[0], 'models', 'yolo11n.onnx'))
        p('score_threshold', 0.45)
        p('max_range', 6.0)
        p('lost_timeout', 1.0)
        p('gate_distance', 1.0)      # 직전 위치에서 이보다 멀리 튄 검출은 다른 사람으로 본다 m
        p('camera_pitch', 0.0)       # 카메라를 위로 든 각도 rad (로봇 모델과 같은 값)
        p('camera_offset_x', 0.084)  # base_link 에서 카메라까지 앞쪽 거리 m
        p('rate', 10.0)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.score_th = g('score_threshold')
        self.max_range = g('max_range')
        self.lost_timeout = g('lost_timeout')
        self.gate = g('gate_distance')
        self.pitch = float(g('camera_pitch'))
        self.cam_x = g('camera_offset_x')

        self.bridge = CvBridge()
        self.rgb = None
        self.depth = None
        self.K = None
        self.last = None          # 직전 사람 위치 (x, y), base_link
        self.last_time = None

        self.detector = g('detector')
        if self.detector == 'yolo' and os.path.exists(g('model_path')):
            self.net = cv2.dnn.readNetFromONNX(g('model_path'))
            self.get_logger().info(f'사람 검출: YOLO ({g("model_path")})')
        else:
            if self.detector == 'yolo':
                self.get_logger().warn(f'YOLO 모델이 없음({g("model_path")}), HOG 로 대신한다')
            self.detector = 'hog'
            self.hog = cv2.HOGDescriptor()
            self.hog.setSVMDetector(cv2.HOGDescriptor_getDefaultPeopleDetector())
            self.get_logger().info('사람 검출: OpenCV HOG')

        self.target_pub = self.create_publisher(PointStamped, '/m1/person_target', 10)
        self.status_pub = self.create_publisher(String, '/m1/status', 10)
        self.debug_pub = self.create_publisher(Image, '/m1/person_debug', 2)
        self.create_subscription(Image, '/camera/color/image_raw', self.on_rgb, qos_profile_sensor_data)
        self.create_subscription(Image, '/camera/depth/image_raw', self.on_depth, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, '/camera/color/camera_info', self.on_info, qos_profile_sensor_data)
        self.create_timer(1.0 / g('rate'), self.tick)

    # ---------- 입력 ----------
    def on_rgb(self, msg):
        self.rgb = (msg.header, self.bridge.imgmsg_to_cv2(msg, 'bgr8'))

    def on_depth(self, msg):
        d = self.bridge.imgmsg_to_cv2(msg, 'passthrough')
        if d.dtype == np.uint16:          # 실물 카메라는 mm 단위 16비트가 많다
            d = d.astype(np.float32) / 1000.0
        self.depth = d

    def on_info(self, msg):
        self.K = (msg.k[0], msg.k[4], msg.k[2], msg.k[5])   # fx, fy, cx, cy

    # ---------- 검출 ----------
    def detect(self, img):
        """사람 상자 목록 [(x1, y1, x2, y2, score)]."""
        h, w = img.shape[:2]
        if self.detector == 'hog':
            rects, weights = self.hog.detectMultiScale(img, winStride=(8, 8), padding=(8, 8), scale=1.05)
            return [(x, y, x + bw, y + bh, float(s)) for (x, y, bw, bh), s in zip(rects, np.ravel(weights))
                    if s > 0.3]
        # YOLO11n: 입력 640x640, 출력 (1, 84, 8400) = [cx, cy, w, h, 클래스 80개 점수]
        s = 640.0 / max(h, w)
        nw, nh = int(round(w * s)), int(round(h * s))
        canvas = np.full((640, 640, 3), 114, np.uint8)
        canvas[:nh, :nw] = cv2.resize(img, (nw, nh))
        blob = cv2.dnn.blobFromImage(canvas, 1 / 255.0, (640, 640), swapRB=True)
        self.net.setInput(blob)
        out = np.squeeze(self.net.forward())
        if out.shape[0] == 84:
            out = out.T
        person = out[:, 4]                      # 클래스 0 = person
        keep = person > self.score_th
        boxes, scores = [], []
        for cx, cy, bw, bh in out[keep, :4]:
            boxes.append([int((cx - bw / 2) / s), int((cy - bh / 2) / s), int(bw / s), int(bh / s)])
        scores = person[keep].tolist()
        idx = cv2.dnn.NMSBoxes(boxes, scores, self.score_th, 0.5) if boxes else []
        res = []
        for i in np.ravel(idx):
            x, y, bw, bh = boxes[i]
            res.append((max(0, x), max(0, y), min(w - 1, x + bw), min(h - 1, y + bh), scores[i]))
        return res

    def locate(self, box):
        """상자 -> base_link 기준 (앞, 왼쪽) 위치. 깊이가 없으면 None."""
        x1, y1, x2, y2, _ = box
        fx, fy, cx, cy = self.K
        dh, dw = self.depth.shape[:2]
        sx, sy = dw / self.rgb[1].shape[1], dh / self.rgb[1].shape[0]
        # 상자 가운데 (가로 40 %, 세로 위쪽 20~60 % = 상체) 영역
        bx1, bx2 = x1 + 0.3 * (x2 - x1), x2 - 0.3 * (x2 - x1)
        by1, by2 = y1 + 0.2 * (y2 - y1), y1 + 0.6 * (y2 - y1)
        patch = self.depth[int(by1 * sy):max(int(by2 * sy), int(by1 * sy) + 1),
                           int(bx1 * sx):max(int(bx2 * sx), int(bx1 * sx) + 1)]
        v = patch[np.isfinite(patch) & (patch > 0.1)]
        if v.size < 10:
            return None
        Z = float(np.median(v))
        if Z > self.max_range:
            return None
        u, vv = (x1 + x2) / 2.0, (by1 + by2) / 2.0
        X = (u - cx) * Z / fx          # 광학 좌표: X 오른쪽, Y 아래, Z 앞
        Y = (vv - cy) * Z / fy
        c, s = math.cos(self.pitch), math.sin(self.pitch)
        forward = Z * c + Y * s + self.cam_x
        left = -X
        return forward, left

    # ---------- 주기 처리 ----------
    def tick(self):
        status = 'LOST'
        if self.rgb is not None and self.depth is not None and self.K is not None:
            header, img = self.rgb
            boxes = self.detect(img)
            cands = []
            for b in boxes:
                p = self.locate(b)
                if p is not None:
                    cands.append((b, p))
            fresh = (self.last_time is not None and
                     (self.get_clock().now() - self.last_time).nanoseconds * 1e-9 < self.lost_timeout)
            chosen = None
            if cands:
                if fresh and self.last is not None:
                    b, p = min(cands, key=lambda c: math.hypot(c[1][0] - self.last[0], c[1][1] - self.last[1]))
                    if math.hypot(p[0] - self.last[0], p[1] - self.last[1]) < self.gate + 0.5:
                        chosen = (b, p)
                else:
                    chosen = max(cands, key=lambda c: (c[0][2] - c[0][0]) * (c[0][3] - c[0][1]))
            if chosen is not None:
                b, (fx_, ly) = chosen
                msg = PointStamped()
                msg.header.stamp = header.stamp
                msg.header.frame_id = 'base_link'
                msg.point.x, msg.point.y = fx_, ly
                self.target_pub.publish(msg)
                self.last, self.last_time = (fx_, ly), self.get_clock().now()
                status = 'TRACKING'
            self.publish_debug(header, img, cands, chosen)
        self.status_pub.publish(String(data=status))

    def publish_debug(self, header, img, cands, chosen):
        if self.debug_pub.get_subscription_count() == 0:
            return
        vis = img.copy()
        for b, p in cands:
            color = (0, 220, 0) if chosen is not None and b is chosen[0] else (0, 160, 255)
            cv2.rectangle(vis, (int(b[0]), int(b[1])), (int(b[2]), int(b[3])), color, 2)
            cv2.putText(vis, f'person {b[4]:.2f}  {math.hypot(*p):.2f} m', (int(b[0]), max(18, int(b[1]) - 6)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2, cv2.LINE_AA)
        out = self.bridge.cv2_to_imgmsg(vis, 'bgr8')
        out.header = header
        self.debug_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = PersonPerceptionRGBD()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
