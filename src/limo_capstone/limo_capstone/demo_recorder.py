#!/usr/bin/env python3
"""시연 기록 노드(시뮬레이션 전용): 영상, 시간별 기록, 성능 요약을 남긴다.

화면 녹화 대신 ROS 토픽만으로 발표용 영상을 만든다.
  demo.mp4       왼쪽: 위에서 본 Gazebo 장면 / 오른쪽 위: SLAM 지도 / 오른쪽 아래: 로봇 카메라
  timeline.csv   0.1 s 간격의 상태, 로봇·사람 실제 위치, 인식 결과
  summary.json   추종 거리 오차, 추적 유지율, 복귀 오차 (Gazebo 실제 위치 기준)
  final_map.png  마지막 지도

성능 수치는 Gazebo 가 아는 실제 위치(/gazebo/model_states)로 계산한다.
"""
import csv
import json
import math
import os

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

W, H = 1600, 720           # 영상 크기
LEFT_W = 960


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def fit(img, w, h):
    """비율을 지키며 w x h 검은 바탕 가운데에 넣는다."""
    out = np.zeros((h, w, 3), np.uint8)
    s = min(w / img.shape[1], h / img.shape[0])
    r = cv2.resize(img, (max(1, int(img.shape[1] * s)), max(1, int(img.shape[0] * s))),
                   interpolation=cv2.INTER_AREA if s < 1 else cv2.INTER_NEAREST)
    y0, x0 = (h - r.shape[0]) // 2, (w - r.shape[1]) // 2
    out[y0:y0 + r.shape[0], x0:x0 + r.shape[1]] = r
    return out


class DemoRecorder(Node):
    def __init__(self):
        super().__init__('demo_recorder')
        self.declare_parameter('output_dir', os.path.expanduser('~/limo_mission'))
        self.declare_parameter('person_model', 'rescuer')
        self.declare_parameter('robot_model', 'limo')
        self.declare_parameter('target_distance', 1.5)
        self.declare_parameter('camera_topic', '/camera/color/image_raw')
        self.out = self.get_parameter('output_dir').value
        self.person_model = self.get_parameter('person_model').value
        self.robot_model = self.get_parameter('robot_model').value
        self.target_distance = self.get_parameter('target_distance').value
        os.makedirs(self.out, exist_ok=True)

        self.bridge = CvBridge()
        self.state = 'INIT'
        self.status = 'LOST'
        self.person = None
        self.robot = None
        self.est = None
        self.est_time = None
        self.grid = None
        self.plan = None
        self.overview = None
        self.cam = None
        self.slam_path = []
        self.rows = []
        self.writer = None
        self.finished = False
        self.done_time = None

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(ModelStates, '/gazebo/model_states', self.on_states, 10)
        self.create_subscription(String, '/m1/status', lambda m: setattr(self, 'status', m.data), 10)
        self.create_subscription(PointStamped, '/m1/person_target', self.on_est, 10)
        self.create_subscription(String, '/mission/state', self.on_state, latched)
        self.create_subscription(OccupancyGrid, '/map', lambda m: setattr(self, 'grid', m), latched)
        self.create_subscription(Path, '/plan', lambda m: setattr(self, 'plan', m), 10)
        self.create_subscription(Image, '/overview/cam/image_raw', self.on_overview, qos_profile_sensor_data)
        self.create_subscription(Image, self.get_parameter('camera_topic').value, self.on_cam,
                                 qos_profile_sensor_data)
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.create_timer(0.1, self.tick)
        self.get_logger().info(f'기록 폴더: {self.out}')

    # ---------- 입력 ----------
    def on_states(self, msg):
        for name, pose in zip(msg.name, msg.pose):
            if name == self.person_model:
                self.person = pose
            elif name == self.robot_model:
                self.robot = pose

    def on_est(self, msg):
        self.est = (msg.point.x, msg.point.y)
        self.est_time = self.get_clock().now()

    def on_state(self, msg):
        self.state = msg.data
        self.get_logger().info(f'임무 상태: {self.state}')

    def on_overview(self, msg):
        self.overview = self.bridge.imgmsg_to_cv2(msg, 'bgr8')

    def on_cam(self, msg):
        self.cam = self.bridge.imgmsg_to_cv2(msg, 'bgr8')

    # ---------- 그리기 ----------
    def render_map(self):
        g = self.grid
        w, h, res = g.info.width, g.info.height, g.info.resolution
        ox, oy = g.info.origin.position.x, g.info.origin.position.y
        d = np.asarray(g.data, dtype=np.int16).reshape(h, w)
        img = np.full((h, w), 128, np.uint8)
        known = d >= 0
        img[known] = (255 - d[known] * 255 // 100).astype(np.uint8)
        k = 4
        img = cv2.cvtColor(cv2.resize(img, (w * k, h * k), interpolation=cv2.INTER_NEAREST), cv2.COLOR_GRAY2BGR)

        def px(x, y):
            return int((x - ox) / res * k), int((y - oy) / res * k)

        if self.plan is not None and len(self.plan.poses) > 1 and self.state in ('RETURN', 'DONE'):
            pts = np.array([px(p.pose.position.x, p.pose.position.y) for p in self.plan.poses], np.int32)
            cv2.polylines(img, [pts], False, (0, 160, 0), 3, cv2.LINE_AA)        # 복귀 계획 경로: 초록
        if len(self.slam_path) > 1:
            pts = np.array([px(x, y) for x, y in self.slam_path], np.int32)
            cv2.polylines(img, [pts], False, (0, 0, 255), 2, cv2.LINE_AA)        # 지나온 길: 빨강
            cv2.drawMarker(img, tuple(int(v) for v in pts[0]), (200, 0, 200), cv2.MARKER_STAR, 22, 3)  # 출발지
            cv2.circle(img, tuple(int(v) for v in pts[-1]), 7, (255, 80, 0), -1, cv2.LINE_AA)          # 로봇
        return cv2.flip(img, 0)

    def compose(self, t):
        canvas = np.zeros((H, W, 3), np.uint8)
        if self.overview is not None:
            canvas[:, :LEFT_W] = fit(self.overview, LEFT_W, H)
        rw = W - LEFT_W
        if self.grid is not None:
            canvas[:H // 2, LEFT_W:] = fit(self.render_map(), rw, H // 2)
        if self.cam is not None:
            canvas[H // 2:, LEFT_W:] = fit(self.cam, rw, H // 2)
        cv2.line(canvas, (LEFT_W, 0), (LEFT_W, H), (60, 60, 60), 2)
        cv2.line(canvas, (LEFT_W, H // 2), (W, H // 2), (60, 60, 60), 2)
        color = {'FOLLOW': (0, 200, 255), 'SAVE_MAP': (255, 200, 0), 'RETURN': (0, 220, 0),
                 'DONE': (0, 220, 0), 'FAILED': (0, 0, 255)}.get(self.state, (200, 200, 200))
        cv2.rectangle(canvas, (0, 0), (430, 44), (0, 0, 0), -1)
        cv2.putText(canvas, f'{self.state}  t={t:5.1f}s', (10, 31), cv2.FONT_HERSHEY_SIMPLEX, 0.9, color, 2,
                    cv2.LINE_AA)
        for text, org in (('Gazebo (overview camera)', (10, H - 12)),
                          ('SLAM map (Cartographer)', (LEFT_W + 10, 24)),
                          ('Robot camera', (LEFT_W + 10, H // 2 + 24))):
            (tw, th), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 0.6, 1)
            cv2.rectangle(canvas, (org[0] - 6, org[1] - th - 6), (org[0] + tw + 6, org[1] + 6), (0, 0, 0), -1)
            cv2.putText(canvas, text, org, cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1, cv2.LINE_AA)
        return canvas

    # ---------- 주기 처리 ----------
    def tick(self):
        if self.finished:
            return
        t = self.get_clock().now().nanoseconds * 1e-9
        try:
            tr = self.tf.lookup_transform('map', 'base_footprint', Time(), timeout=Duration(seconds=0.0))
            self.slam_path.append((tr.transform.translation.x, tr.transform.translation.y))
        except Exception:
            pass

        row = {'sim_time': round(t, 2), 'state': self.state, 'status': self.status}
        if self.robot is not None:
            row.update(robot_x=round(self.robot.position.x, 3), robot_y=round(self.robot.position.y, 3),
                       robot_yaw=round(yaw_of(self.robot.orientation), 3))
        if self.person is not None:
            row.update(person_x=round(self.person.position.x, 3), person_y=round(self.person.position.y, 3))
        if self.robot is not None and self.person is not None:
            dx = self.person.position.x - self.robot.position.x
            dy = self.person.position.y - self.robot.position.y
            row['gt_distance'] = round(math.hypot(dx, dy), 3)
            fresh = self.est_time is not None and (self.get_clock().now() - self.est_time).nanoseconds < 0.5e9
            if fresh:
                yaw = yaw_of(self.robot.orientation)
                gx = math.cos(yaw) * dx + math.sin(yaw) * dy
                gy = -math.sin(yaw) * dx + math.cos(yaw) * dy
                row['est_x'] = round(self.est[0], 3)
                row['est_y'] = round(self.est[1], 3)
                row['est_error'] = round(math.hypot(self.est[0] - gx, self.est[1] - gy), 3)
        self.rows.append(row)

        if self.overview is not None:      # 위에서 본 장면이 들어오기 전 검은 화면은 찍지 않는다
            frame = self.compose(t)
            if self.writer is None:
                self.writer = cv2.VideoWriter(os.path.join(self.out, 'demo.mp4'),
                                              cv2.VideoWriter_fourcc(*'mp4v'), 10.0, (W, H))
            self.writer.write(frame)
            if len(self.rows) % 50 == 0:
                cv2.imwrite(os.path.join(self.out, 'latest_frame.jpg'), frame)

        if self.state in ('DONE', 'FAILED'):
            if self.done_time is None:
                self.done_time = t
            elif t - self.done_time > 3.0:     # 끝난 뒤 3초 더 찍고 마무리
                self.finish()

    # ---------- 마무리 ----------
    def finish(self):
        if self.finished:
            return
        self.finished = True
        if self.writer is not None:
            self.writer.release()
        if self.grid is not None:
            cv2.imwrite(os.path.join(self.out, 'final_map.png'), self.render_map())
        if self.overview is not None:
            cv2.imwrite(os.path.join(self.out, 'final_overview.jpg'), self.overview)
        keys = ['sim_time', 'state', 'status', 'robot_x', 'robot_y', 'robot_yaw', 'person_x', 'person_y',
                'gt_distance', 'est_x', 'est_y', 'est_error']
        with open(os.path.join(self.out, 'timeline.csv'), 'w', newline='') as f:
            wr = csv.DictWriter(f, fieldnames=keys)
            wr.writeheader()
            wr.writerows(self.rows)
        with open(os.path.join(self.out, 'summary.json'), 'w') as f:
            json.dump(self.summarize(), f, indent=1, ensure_ascii=False)
        self.get_logger().info('기록 저장 완료: demo.mp4, timeline.csv, summary.json, final_map.png')

    def summarize(self):
        s = {'final_state': self.state, 'target_distance_m': self.target_distance}
        fol = [r for r in self.rows if r['state'] == 'FOLLOW' and 'gt_distance' in r]
        if fol:
            # 사람이 걷는 동안만 본다(멈춘 뒤 서서 기다리는 구간 제외)
            moving = []
            for a, b in zip(fol[:-1], fol[1:]):
                dt = b['sim_time'] - a['sim_time']
                if dt > 0 and math.hypot(b['person_x'] - a['person_x'], b['person_y'] - a['person_y']) / dt > 0.05:
                    moving.append(b)
            use = moving or fol
            d = np.array([r['gt_distance'] for r in use])
            s['follow'] = {
                'duration_s': round(fol[-1]['sim_time'] - fol[0]['sim_time'], 1),
                'samples_person_moving': len(moving),
                'distance_mean_m': round(float(d.mean()), 3),
                'distance_min_m': round(float(d.min()), 3),
                'distance_max_m': round(float(d.max()), 3),
                'distance_abs_error_mean_m': round(float(np.abs(d - self.target_distance).mean()), 3),
                'tracking_ratio': round(sum(r['status'] == 'TRACKING' for r in use) / len(use), 3),
            }
            errs = [r['est_error'] for r in use if 'est_error' in r]
            if errs:
                s['follow']['perception_error_mean_m'] = round(float(np.mean(errs)), 3)
                s['follow']['perception_error_p95_m'] = round(float(np.percentile(errs, 95)), 3)
            home = (fol[0]['robot_x'], fol[0]['robot_y'])
            s['home_gt'] = [home[0], home[1]]
            ret = [r for r in self.rows if r['state'] == 'RETURN' and 'robot_x' in r]
            last = [r for r in self.rows if 'robot_x' in r][-1]
            s['return'] = {
                'duration_s': round(ret[-1]['sim_time'] - ret[0]['sim_time'], 1) if ret else None,
                'start_distance_from_home_m': round(math.hypot(ret[0]['robot_x'] - home[0],
                                                               ret[0]['robot_y'] - home[1]), 3) if ret else None,
                'final_distance_from_home_m': round(math.hypot(last['robot_x'] - home[0],
                                                               last['robot_y'] - home[1]), 3),
            }
        return s


def main(args=None):
    rclpy.init(args=args)
    node = DemoRecorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.finish()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
