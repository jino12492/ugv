#!/usr/bin/env python3
"""임무 상태 관리: 사람 추종 -> 지도 저장 -> 저장한 지도로 출발지 복귀.

상태
  WAIT_TARGET  사람이 보일 때까지 대기
  FOLLOW       limo_follower 의 속도 명령(/m1/cmd_vel)을 /cmd_vel 로 넘겨 준다. 그동안 SLAM 이 지도를 만든다.
  SAVE_MAP     정지 -> 지도 저장(pgm + yaml, pbstream) -> 복귀 주행 묶음(Nav2) 실행
  RETURN       출발지(추종을 시작한 자리)를 목표로 Nav2 가 주행한다.
  DONE / FAILED

복귀 명령
  실물에서는 구조대원이 버튼을 누르는 자리다. 여기서는 토픽으로 받는다.
      ros2 topic pub --once /mission/command std_msgs/msg/String "data: return"
  auto_return 이 참이면, 충분히 따라간 뒤 사람이 멈춰 로봇도 stop_hold_sec 동안 서 있을 때 자동으로 복귀한다.
"""
import json
import math
import os
import signal
import subprocess
import threading
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class MissionManager(Node):
    def __init__(self):
        super().__init__('mission_manager')
        self.declare_parameter('output_dir', os.path.expanduser('~/limo_mission'))
        self.declare_parameter('auto_return', True)
        self.declare_parameter('stop_hold_sec', 6.0)      # 이만큼 서 있으면 추종이 끝난 것으로 본다
        self.declare_parameter('min_follow_dist', 5.0)    # 이만큼은 따라간 뒤에만 자동 복귀
        self.declare_parameter('return_launch', 'return_nav.launch.py')
        self.declare_parameter('return_params', 'nav2_return.yaml')   # config/ 안의 Nav2 설정 파일 이름
        self.declare_parameter('return_timeout_sec', 180.0)
        self.output_dir = self.get_parameter('output_dir').value
        self.auto_return = self.get_parameter('auto_return').value
        self.stop_hold_sec = self.get_parameter('stop_hold_sec').value
        self.min_follow_dist = self.get_parameter('min_follow_dist').value
        self.return_launch = self.get_parameter('return_launch').value
        self.return_params = self.get_parameter('return_params').value
        self.return_timeout = self.get_parameter('return_timeout_sec').value
        os.makedirs(self.output_dir, exist_ok=True)

        self.state = None
        self.cg = ReentrantCallbackGroup()
        self.follow_cmd = Twist()
        self.follow_cmd_time = None
        self.status = 'LOST'
        self.odom_xy = None
        self.travelled = 0.0
        self.still_since = None
        self.home = None            # 출발지 (x, y, yaw), map 좌표계
        self.return_requested = False
        self.nav_proc = None
        self.worker = None
        self.result = {'events': []}

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state_pub = self.create_publisher(String, '/mission/state', latched)
        self.create_subscription(Twist, '/m1/cmd_vel', self.on_follow_cmd, 10, callback_group=self.cg)
        self.create_subscription(String, '/m1/status', self.on_status, 10, callback_group=self.cg)
        self.create_subscription(String, '/mission/command', self.on_command, 10, callback_group=self.cg)
        self.create_subscription(Odometry, '/odometry', self.on_odom, 10, callback_group=self.cg)
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose', callback_group=self.cg)
        self.create_timer(0.05, self.tick, callback_group=self.cg)
        self.set_state('WAIT_TARGET')

    # ---------- 입력 ----------
    def on_follow_cmd(self, msg):
        self.follow_cmd = msg
        self.follow_cmd_time = self.get_clock().now()

    def on_status(self, msg):
        self.status = msg.data

    def on_command(self, msg):
        cmd = msg.data.strip().lower()
        self.get_logger().info(f'명령 수신: {cmd}')
        if cmd == 'return':
            self.return_requested = True
        elif cmd == 'stop':
            self.set_state('DONE')

    def on_odom(self, msg):
        p = msg.pose.pose.position
        if self.odom_xy is not None and self.state == 'FOLLOW':
            self.travelled += math.hypot(p.x - self.odom_xy[0], p.y - self.odom_xy[1])
        self.odom_xy = (p.x, p.y)
        v = msg.twist.twist
        moving = abs(v.linear.x) > 0.02 or abs(v.angular.z) > 0.05
        if moving:
            self.still_since = None
        elif self.still_since is None:
            self.still_since = self.get_clock().now()

    # ---------- 도구 ----------
    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def set_state(self, s):
        if s == self.state:
            return
        self.state = s
        self.result['events'].append({'sim_time': round(self.now_s(), 2), 'state': s})
        self.state_pub.publish(String(data=s))
        self.get_logger().info(f'=== 상태: {s} ===')

    def robot_pose_in_map(self):
        try:
            t = self.tf.lookup_transform('map', 'base_footprint', Time(), timeout=Duration(seconds=0.0))
        except Exception:
            return None
        tr = t.transform
        return (tr.translation.x, tr.translation.y, yaw_of(tr.rotation))

    def stop_robot(self):
        self.cmd_pub.publish(Twist())

    # ---------- 주기 처리 ----------
    def tick(self):
        if self.state == 'WAIT_TARGET':
            self.stop_robot()
            if self.status == 'TRACKING':
                pose = self.robot_pose_in_map()
                if pose is not None:
                    self.home = pose
                    self.result['home'] = [round(v, 3) for v in pose]
                    self.get_logger().info(f'출발지 기록: x={pose[0]:.2f} y={pose[1]:.2f}')
                    self.set_state('FOLLOW')
        elif self.state == 'FOLLOW':
            fresh = (self.follow_cmd_time is not None and
                     (self.get_clock().now() - self.follow_cmd_time).nanoseconds < 0.5e9)
            self.cmd_pub.publish(self.follow_cmd if fresh else Twist())
            still = (self.still_since is not None and
                     (self.get_clock().now() - self.still_since).nanoseconds * 1e-9 > self.stop_hold_sec)
            auto = self.auto_return and still and self.travelled > self.min_follow_dist
            if self.return_requested or auto:
                why = '명령' if self.return_requested else f'{self.stop_hold_sec:.0f}초 정지'
                self.get_logger().info(f'추종 종료({why}), 따라간 거리 {self.travelled:.1f} m')
                self.result['follow_distance_m'] = round(self.travelled, 2)
                self.stop_robot()
                self.set_state('SAVE_MAP')
                self.worker = threading.Thread(target=self.save_and_return, daemon=True)
                self.worker.start()
        elif self.state == 'SAVE_MAP':
            self.stop_robot()
        # RETURN 동안에는 Nav2 가 /cmd_vel 을 내므로 여기서는 내지 않는다.

    # ---------- 지도 저장과 복귀 (별도 스레드) ----------
    def save_and_return(self):
        try:
            time.sleep(1.0)
            base = os.path.join(self.output_dir, 'map')
            self.get_logger().info(f'지도 저장: {base}.pgm / .yaml')
            r = subprocess.run(
                ['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', base,
                 '--ros-args', '-p', 'use_sim_time:=true', '-p', 'save_map_timeout:=10.0',
                 '-p', 'map_subscribe_transient_local:=true'],
                capture_output=True, text=True, timeout=60)
            if not os.path.exists(base + '.yaml'):
                self.get_logger().error('지도 저장 실패\n' + r.stdout[-600:] + r.stderr[-600:])
                self.finish(False, 'map_save_failed')
                return
            self.result['map_yaml'] = base + '.yaml'

            # Cartographer 내부 상태(pbstream)도 남긴다. 실패해도 복귀에는 지장 없다.
            try:
                subprocess.run(
                    ['ros2', 'service', 'call', '/write_state', 'cartographer_ros_msgs/srv/WriteState',
                     f"{{filename: '{base}.pbstream', include_unfinished_submaps: true}}"],
                    capture_output=True, text=True, timeout=30)
                self.result['map_pbstream'] = os.path.exists(base + '.pbstream')
            except Exception as e:  # noqa: BLE001
                self.get_logger().warn(f'pbstream 저장 건너뜀: {e}')

            # Humble 의 Nav2 는 부하가 크면 기동 중 노드 응답이 유실돼 lifecycle_manager 가 멈추는
            # 일이 가끔 있다(시뮬레이션에서 확인). 그래서 60초 안에 준비되지 않으면 다시 띄운다.
            ready = False
            for attempt in range(3):
                self.get_logger().info(f'저장한 지도로 복귀 주행 묶음(Nav2) 실행 (시도 {attempt + 1}/3)')
                log = open(os.path.join(self.output_dir, f'return_nav_{attempt + 1}.log'), 'w')
                self.nav_proc = subprocess.Popen(
                    ['ros2', 'launch', 'limo_capstone', self.return_launch, f'map:={base}.yaml',
                     f'params:={self.return_params}'],
                    stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
                if self.wait_nav2_active(60.0):
                    ready = True
                    break
                self.get_logger().warn('Nav2 가 60초 안에 준비되지 않음, 다시 띄운다')
                self.shutdown_children()
                time.sleep(5.0)
            if not ready:
                self.finish(False, 'nav2_not_ready')
                return
            time.sleep(5.0)   # costmap 이 지도와 라이다를 받아 채워질 시간

            goal = NavigateToPose.Goal()
            goal.pose = PoseStamped()
            goal.pose.header.frame_id = 'map'
            goal.pose.header.stamp = self.get_clock().now().to_msg()
            goal.pose.pose.position.x = self.home[0]
            goal.pose.pose.position.y = self.home[1]
            goal.pose.pose.orientation.z = math.sin(self.home[2] / 2.0)
            goal.pose.pose.orientation.w = math.cos(self.home[2] / 2.0)

            start = self.robot_pose_in_map()
            if start is not None:
                self.result['return_start'] = [round(v, 3) for v in start]
            self.set_state('RETURN')
            handle = None
            for attempt in range(5):          # 막 켜진 Nav2 가 첫 목표를 거절할 수 있어 몇 번 다시 보낸다
                fut = self.nav.send_goal_async(goal)
                while not fut.done():
                    time.sleep(0.05)
                handle = fut.result()
                if handle is not None and handle.accepted:
                    break
                self.get_logger().warn(f'복귀 목표 거절됨, 재시도 {attempt + 1}')
                time.sleep(3.0)
            if handle is None or not handle.accepted:
                self.finish(False, 'goal_rejected')
                return
            self.get_logger().info(f'복귀 목표 전송: x={self.home[0]:.2f} y={self.home[1]:.2f}')
            rfut = handle.get_result_async()
            t0 = time.time()
            while not rfut.done():
                if time.time() - t0 > self.return_timeout:
                    handle.cancel_goal_async()
                    self.finish(False, 'return_timeout')
                    return
                time.sleep(0.1)
            ok = rfut.result().status == GoalStatus.STATUS_SUCCEEDED
            self.finish(ok, 'ok' if ok else f'nav2_status_{rfut.result().status}')
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f'복귀 처리 중 오류: {e}')
            self.finish(False, f'exception: {e}')

    def wait_nav2_active(self, timeout):
        """navigate_to_pose 서버가 뜨고, bt_navigator 가 활성(active) 상태가 될 때까지 기다린다."""
        t0 = time.time()
        if not self.nav.wait_for_server(timeout_sec=timeout):
            return False
        while time.time() - t0 < timeout:
            # --no-daemon: ros2 daemon 이 망가져 있으면 이 질의가 계속 실패해 복귀를 못 한다(실제로 겪음)
            r = subprocess.run(['ros2', 'lifecycle', 'get', '--no-daemon', '/bt_navigator'],
                               capture_output=True, text=True, timeout=15)
            if r.stdout.startswith('active'):
                return True
            time.sleep(2.0)
        return False

    def finish(self, ok, reason):
        self.stop_robot()
        pose = self.robot_pose_in_map()
        if pose is not None and self.home is not None:
            err = math.hypot(pose[0] - self.home[0], pose[1] - self.home[1])
            self.result['final_pose'] = [round(v, 3) for v in pose]
            self.result['home_error_m_slam'] = round(err, 3)
            self.get_logger().info(f'출발지까지 남은 거리(SLAM 추정): {err:.2f} m')
        self.result['return_success'] = bool(ok)
        self.result['reason'] = reason
        self.set_state('DONE' if ok else 'FAILED')
        with open(os.path.join(self.output_dir, 'mission_result.json'), 'w') as f:
            json.dump(self.result, f, indent=1, ensure_ascii=False)

    def shutdown_children(self):
        if self.nav_proc is not None and self.nav_proc.poll() is None:
            try:
                os.killpg(os.getpgid(self.nav_proc.pid), signal.SIGINT)
                self.nav_proc.wait(timeout=15)
            except ProcessLookupError:
                pass
            except subprocess.TimeoutExpired:
                os.killpg(os.getpgid(self.nav_proc.pid), signal.SIGKILL)


def main(args=None):
    rclpy.init(args=args)
    node = MissionManager()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown_children()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
