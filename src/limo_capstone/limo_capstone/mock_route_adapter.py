#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

class MockRouteAdapter(Node):
    def __init__(self):
        super().__init__('mock_route_adapter')
        
        self.status_sub = self.create_subscription(
            String, '/m1/status', self.status_callback, 10)
            
        self.recording = False
        self.get_logger().info("Mock Route Adapter Started")

    def status_callback(self, msg):
        status = msg.data
        if status == "TRACKING" and not self.recording:
            self.get_logger().info("M1 status is TRACKING. Emitting START RECORDING signal to M4.")
            self.recording = True
        elif status != "TRACKING" and self.recording:
            self.get_logger().info(f"M1 status is {status}. Emitting STOP RECORDING signal to M4.")
            self.recording = False

def main(args=None):
    rclpy.init(args=args)
    node = MockRouteAdapter()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
