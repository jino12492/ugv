#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
import math

class LimoObstacleAvoidance(Node):
    def __init__(self):
        super().__init__('limo_obstacle_avoidance')
        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, rclpy.qos.qos_profile_sensor_data)
        
        self.estop_pub = self.create_publisher(Bool, '/e_stop', 10)
        
        self.declare_parameter('box_x_min', 0.01)
        self.declare_parameter('box_x_max', 0.3)
        self.declare_parameter('box_y_min', -0.15)
        self.declare_parameter('box_y_max', 0.15)
        
        self.box_x_min = self.get_parameter('box_x_min').value
        self.box_x_max = self.get_parameter('box_x_max').value
        self.box_y_min = self.get_parameter('box_y_min').value
        self.box_y_max = self.get_parameter('box_y_max').value
        
        self.get_logger().info("Limo Obstacle Avoidance Node Started")

    def scan_callback(self, msg):
        estop = Bool()
        estop.data = False
        
        angle_min = msg.angle_min
        angle_increment = msg.angle_increment
        
        for i, distance in enumerate(msg.ranges):
            if math.isinf(distance) or math.isnan(distance):
                continue
                
            angle = angle_min + i * angle_increment
            x = distance * math.cos(angle)
            y = distance * math.sin(angle)
            
            if self.box_x_min < x < self.box_x_max and self.box_y_min < y < self.box_y_max:
                estop.data = True
                break
                
        self.estop_pub.publish(estop)

def main(args=None):
    rclpy.init(args=args)
    node = LimoObstacleAvoidance()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
