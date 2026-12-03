#!/usr/bin/env python3
"""사람이 지나간 길을 따라가는 추종 노드.

limo_follower 는 "지금 사람이 있는 곳"으로 곧장 간다. 사람이 기둥이나 모퉁이를 돌아가면
로봇은 그 안쪽을 가로질러 가다가 장애물에 부딪힌다(시뮬레이션에서 확인).
이 노드는 사람이 실제로 밟고 간 자리를 점으로 이어 두고(자취), 그 선을 따라간다.
사람이 지나간 곳은 비어 있는 곳이므로 모퉁이를 가로지르지 않는다.

  입력  /m1/person_target (PointStamped, base_link 기준 사람 위치)
        odom_topic        (Odometry, 로봇 위치. 자취를 고정 좌표계에 쌓는 데 쓴다)
        /e_stop           (Bool, 앞이 막혔을 때 참)
  출력  /m1/cmd_vel       (Twist)

동작
  - 사람과의 "자취를 따라 잰 거리"를 target_distance 로 유지한다.
  - 자취 위에서 lookahead 만큼 앞선 점을 보고 조향한다.
  - 다 따라가서 설 때는 사람 쪽으로 몸을 돌려 카메라 시야에 사람을 둔다.
  - 사람을 놓치면 마지막으로 본 자리까지 자취를 따라 가고, 거기서 사람이 가던 방향으로
    몸을 돌린 뒤 같은 쪽으로 천천히 돌면서 다시 찾는다. 카메라 시야(좌우 약 34도)가 좁아
    사람이 모퉁이를 돌면 놓치기 쉬워서 필요하다.
  - /e_stop 이면 전진만 막고 제자리 회전은 허용한다(벽을 보고 선 채로 굳지 않게).
"""
import math

import rclpy
from geometry_msgs.msg import PointStamped, Twist
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from std_msgs.msg import Bool


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


class LimoTrailFollower(Node):
    def __init__(self):
        super().__init__('limo_trail_follower')
        p = self.declare_parameter
        p('target_distance', 1.5)     # 사람과 유지할 거리(자취를 따라 잰 길이) m
        p('lookahead', 0.6)           # 조향 기준점까지 거리 m
        p('trail_spacing', 0.15)      # 자취 점 간격 m
        p('smoothing', 0.3)           # 사람 위치 평활 계수(0~1, 작을수록 부드럽고 느리다)
        p('p_gain_linear', 1.0)
        p('p_gain_angular', 2.0)
        p('max_linear', 0.5)
        p('max_angular', 1.0)
        p('turn_in_place_angle', 0.9) # 방향이 이보다 틀어지면 멈춰서 먼저 돈다 rad
        p('lost_timeout', 1.0)        # 이 시간 동안 사람 위치가 안 오면 놓친 것으로 본다 s
        p('search_angular', 0.6)      # 놓쳤을 때 돌면서 찾는 속도 rad/s
        p('search_max_angle', 7.0)    # 이만큼 돌아도 못 찾으면 멈춘다 rad
        p('odom_topic', '/odom')
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.target_distance = g('target_distance')
        self.lookahead = g('lookahead')
        self.trail_spacing = g('trail_spacing')
        self.smoothing = g('smoothing')
        self.kv = g('p_gain_linear')
        self.kw = g('p_gain_angular')
        self.v_max = g('max_linear')
        self.w_max = g('max_angular')
        self.turn_in_place = g('turn_in_place_angle')
        self.lost_timeout = g('lost_timeout')
        self.search_w = g('search_angular')
        self.search_max = g('search_max_angle')
        self.search_turned = 0.0    # 찾느라 돈 각도 누적
        self.search_dir = 0.0       # 찾을 때 도는 방향(+1 왼쪽, -1 오른쪽, 0 은 찾는 중 아님)
        self.prev_yaw = None

        self.pose = None            # 로봇 (x, y, yaw), odom 좌표계
        self.trail = []             # 사람이 지나간 점들, odom 좌표계
        self.idx = 0                # 로봇에 가장 가까운 자취 점 번호
        self.person = None          # 마지막으로 본 사람 위치, odom 좌표계
        self.last_seen = None
        self.e_stop = False

        self.cmd_pub = self.create_publisher(Twist, '/m1/cmd_vel', 10)
        self.trail_pub = self.create_publisher(Path, '/m1/person_trail', 1)
        self.create_subscription(PointStamped, '/m1/person_target', self.on_target, 10)
        self.create_subscription(Odometry, g('odom_topic'), self.on_odom, 10)
        self.create_subscription(Bool, '/e_stop', lambda m: setattr(self, 'e_stop', m.data), 10)
        self.create_timer(0.05, self.control_loop)
        self.create_timer(0.5, self.publish_trail)
        self.get_logger().info('자취 추종 노드 시작')

    def on_odom(self, msg):
        p = msg.pose.pose
        self.pose = (p.position.x, p.position.y, yaw_of(p.orientation))
        self.frame = msg.header.frame_id or 'odom'

    def on_target(self, msg):
        if self.pose is None:
            return
        x, y, yaw = self.pose
        px = x + math.cos(yaw) * msg.point.x - math.sin(yaw) * msg.point.y
        py = y + math.sin(yaw) * msg.point.x + math.cos(yaw) * msg.point.y
        # 측정 잡음이 그대로 자취에 쌓이면 사람이 서 있어도 자취가 조금씩 길어져 로봇이 계속 다가간다.
        # 그래서 위치를 평활한 뒤에 쓴다. 오래 못 보다가 다시 본 경우에는 새 값으로 바로 바꾼다.
        if self.person is None or not self.tracking():
            self.person = (px, py)
        else:
            k = self.smoothing
            self.person = (self.person[0] + k * (px - self.person[0]),
                           self.person[1] + k * (py - self.person[1]))
        px, py = self.person
        self.last_seen = self.get_clock().now()
        if not self.trail:
            self.trail = [(x, y)]          # 자취가 로봇 자리에서 시작하게 한다
        if math.hypot(px - self.trail[-1][0], py - self.trail[-1][1]) >= self.trail_spacing:
            self.trail.append((px, py))

    def tracking(self):
        return (self.last_seen is not None and
                (self.get_clock().now() - self.last_seen).nanoseconds * 1e-9 < self.lost_timeout)

    def control_loop(self):
        cmd = Twist()
        if self.pose is None or len(self.trail) < 2:
            self.cmd_pub.publish(cmd)
            return
        x, y, yaw = self.pose

        # 1) 자취에서 로봇에 가장 가까운 점 (지나온 쪽으로 되돌아가지 않게 앞쪽만 찾는다)
        end = min(len(self.trail), self.idx + 40)
        self.idx = min(range(self.idx, end),
                       key=lambda i: math.hypot(self.trail[i][0] - x, self.trail[i][1] - y))

        # 2) 그 점부터 자취 끝(사람)까지 남은 길이, 그리고 조향 기준점
        remain = 0.0
        look = None
        for i in range(self.idx, len(self.trail) - 1):
            remain += math.hypot(self.trail[i + 1][0] - self.trail[i][0],
                                 self.trail[i + 1][1] - self.trail[i][1])
            if look is None and remain >= self.lookahead:
                look = self.trail[i + 1]
        if look is None:
            look = self.trail[-1]

        tracking = self.tracking()
        dyaw = 0.0 if self.prev_yaw is None else wrap(yaw - self.prev_yaw)
        self.prev_yaw = yaw
        # 사람이 보이는 동안은 target_distance 를 남기고, 놓쳤으면 마지막 본 자리까지 간다.
        # 직선 거리로도 한 번 더 본다: 사람이 되돌아오거나 자취가 실제보다 길게 쌓였어도
        # 직선으로 target_distance 안이면 더 다가가지 않는다.
        if tracking and self.person is not None:
            direct = math.hypot(self.person[0] - x, self.person[1] - y)
            gap = min(remain, direct) - self.target_distance
        else:
            gap = remain - 0.1

        if tracking:
            self.search_turned = 0.0
            self.search_dir = 0.0
        if gap > 0.05:
            alpha = wrap(math.atan2(look[1] - y, look[0] - x) - yaw)
            cmd.angular.z = clamp(self.kw * alpha, -self.w_max, self.w_max)
            if abs(alpha) < self.turn_in_place:
                cmd.linear.x = clamp(self.kv * gap, 0.0, self.v_max) * max(0.0, math.cos(alpha))
        elif tracking and self.person is not None:
            # 거리는 충분히 가깝다. 서서 사람 쪽을 바라본다.
            beta = wrap(math.atan2(self.person[1] - y, self.person[0] - x) - yaw)
            if abs(beta) > 0.15:
                cmd.angular.z = clamp(self.kw * beta, -self.w_max, self.w_max)
        elif not tracking:
            # 마지막으로 본 자리에 왔는데 사람이 안 보인다: 사람이 가던 방향부터 본 뒤 돌면서 찾는다.
            if self.search_dir == 0.0:      # 찾기 시작: 도는 방향을 한 번 정한다
                heading, turn = self.trail_end_direction()
                err = wrap(heading - yaw)
                self.search_dir = (1.0 if err > 0 else -1.0) if abs(err) > 0.15 else turn
                self.get_logger().info('사람을 놓침: 마지막 본 자리에서 돌며 찾는다')
            self.search_turned += abs(dyaw)
            if self.search_turned < self.search_max:
                cmd.angular.z = self.search_dir * self.search_w

        if self.e_stop:
            cmd.linear.x = 0.0     # 앞이 막혔으면 전진만 막는다
        self.cmd_pub.publish(cmd)

    def trail_end_direction(self):
        """자취 끝에서 사람이 가던 방향(rad)과, 그 직전에 꺾던 쪽(+1 왼쪽, -1 오른쪽)."""
        n = len(self.trail)
        a, b = self.trail[max(0, n - 4)], self.trail[-1]
        heading = math.atan2(b[1] - a[1], b[0] - a[0])
        c = self.trail[max(0, n - 8)]
        before = math.atan2(a[1] - c[1], a[0] - c[0]) if (a != c) else heading
        turn = 1.0 if wrap(heading - before) >= 0 else -1.0
        return heading, turn

    def publish_trail(self):
        if len(self.trail) < 2:
            return
        path = Path()
        path.header.frame_id = getattr(self, 'frame', 'odom')
        path.header.stamp = self.get_clock().now().to_msg()
        for px, py in self.trail[self.idx:]:
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x = px
            ps.pose.position.y = py
            ps.pose.orientation.w = 1.0
            path.poses.append(ps)
        self.trail_pub.publish(path)


def main(args=None):
    rclpy.init(args=args)
    node = LimoTrailFollower()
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
