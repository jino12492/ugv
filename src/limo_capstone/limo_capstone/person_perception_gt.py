#!/usr/bin/env python3
"""시뮬레이션 전용 사람 위치 노드: Gazebo 가 아는 실제 위치를 그대로 쓴다.

카메라 인식(person_perception_rgbd)을 붙이기 전에 추종 -> 지도 -> 복귀 흐름을 먼저
확인하려고 만든 대역이다. 실물에서는 쓸 수 없다. 출력 형식은 limo_perception 과 같다.

  출력  /m1/person_target (PointStamped, base_link 기준 x=앞, y=왼쪽)
        /m1/status        (String: TRACKING / LOST)

카메라와 조건을 비슷하게 하려고 시야각·거리 제한과 측정 잡음을 넣는다.
"""
import math
import random

import rclpy
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from std_msgs.msg import String


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class PersonPerceptionGT(Node):
    def __init__(self):
        super().__init__('person_perception_gt')
        self.declare_parameter('person_model', 'rescuer')
        self.declare_parameter('robot_model', 'limo')
        self.declare_parameter('half_fov', 0.6)       # rad, 카메라 수평 화각의 절반
        self.declare_parameter('max_range', 6.0)      # m
        self.declare_parameter('noise_std', 0.03)     # m
        self.person_model = self.get_parameter('person_model').value
        self.robot_model = self.get_parameter('robot_model').value
        self.half_fov = self.get_parameter('half_fov').value
        self.max_range = self.get_parameter('max_range').value
        self.noise_std = self.get_parameter('noise_std').value

        self.person = None
        self.robot = None
        self.target_pub = self.create_publisher(PointStamped, '/m1/person_target', 10)
        self.status_pub = self.create_publisher(String, '/m1/status', 10)
        self.create_subscription(ModelStates, '/gazebo/model_states', self.on_states, 10)
        self.create_timer(0.1, self.tick)
        self.get_logger().info('사람 위치: Gazebo 실제 위치 사용 (시뮬레이션 전용)')

    def on_states(self, msg):
        for name, pose in zip(msg.name, msg.pose):
            if name == self.person_model:
                self.person = pose
            elif name == self.robot_model:
                self.robot = pose

    def tick(self):
        status = String(data='LOST')
        if self.person is not None and self.robot is not None:
            dx = self.person.position.x - self.robot.position.x
            dy = self.person.position.y - self.robot.position.y
            yaw = yaw_of(self.robot.orientation)
            x = math.cos(yaw) * dx + math.sin(yaw) * dy
            y = -math.sin(yaw) * dx + math.cos(yaw) * dy
            rng = math.hypot(x, y)
            if rng < self.max_range and abs(math.atan2(y, x)) < self.half_fov:
                msg = PointStamped()
                msg.header.stamp = self.get_clock().now().to_msg()
                msg.header.frame_id = 'base_link'
                msg.point.x = x + random.gauss(0.0, self.noise_std)
                msg.point.y = y + random.gauss(0.0, self.noise_std)
                self.target_pub.publish(msg)
                status.data = 'TRACKING'
        self.status_pub.publish(status)


def main(args=None):
    rclpy.init(args=args)
    node = PersonPerceptionGT()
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
