#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PointStamped
from std_msgs.msg import String

class MockLimoPerception(Node):
    def __init__(self):
        super().__init__('limo_perception')
        self.target_pub = self.create_publisher(PointStamped, '/m1/person_target', 10)
        self.status_pub = self.create_publisher(String, '/m1/status', 10)
        
        self.timer = self.create_timer(0.5, self.timer_callback)
        self.get_logger().info("Limo Perception Node Started (Mock)")

    def timer_callback(self):
        # Mock target position (x=distance, y=lateral offset)
        msg = PointStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.point.x = 1.0  # 1 meter away
        msg.point.y = 0.0  # straight ahead
        msg.point.z = 0.0
        
        status_msg = String()
        status_msg.data = "TRACKING"

        self.target_pub.publish(msg)
        self.status_pub.publish(status_msg)

def main(args=None):
    rclpy.init(args=args)
    node = MockLimoPerception()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
