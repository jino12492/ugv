#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PointStamped
from std_msgs.msg import String, Bool

class LimoFollower(Node):
    def __init__(self):
        super().__init__('limo_follower')
        
        self.cmd_pub = self.create_publisher(Twist, '/m1/cmd_vel', 10)
        
        self.target_sub = self.create_subscription(
            PointStamped, '/m1/person_target', self.target_callback, 10)
        
        self.estop_sub = self.create_subscription(
            Bool, '/e_stop', self.estop_callback, 10)
            
        self.declare_parameter('target_distance', 1.0)
        self.declare_parameter('p_gain_linear', 0.5)
        self.declare_parameter('p_gain_angular', 1.0)
        
        self.target_distance = self.get_parameter('target_distance').value
        self.p_gain_linear = self.get_parameter('p_gain_linear').value
        self.p_gain_angular = self.get_parameter('p_gain_angular').value
        
        self.e_stop_active = False
        self.last_target_time = self.get_clock().now()
        
        self.timer = self.create_timer(0.1, self.control_loop)
        
        self.current_target = None
        self.get_logger().info("Limo Follower Node Started")

    def target_callback(self, msg):
        self.current_target = msg
        self.last_target_time = self.get_clock().now()

    def estop_callback(self, msg):
        self.e_stop_active = msg.data

    def control_loop(self):
        cmd = Twist()
        
        # Timeout check (1.0 seconds)
        time_since_target = (self.get_clock().now() - self.last_target_time).nanoseconds / 1e9
        if time_since_target > 1.0 or self.current_target is None:
            self.cmd_pub.publish(cmd)  # Stop
            return
            
        if self.e_stop_active:
            self.cmd_pub.publish(cmd)  # Stop
            return
            
        # P-Control
        error_x = self.current_target.point.x - self.target_distance
        error_y = self.current_target.point.y
        
        cmd.linear.x = min(max(error_x * self.p_gain_linear, -0.2), 0.5)
        cmd.angular.z = min(max(error_y * self.p_gain_angular, -0.5), 0.5)
        
        # Stop if too close or within deadband
        if abs(error_x) < 0.1:
            cmd.linear.x = 0.0
            
        self.cmd_pub.publish(cmd)

def main(args=None):
    rclpy.init(args=args)
    node = LimoFollower()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
