#!/usr/bin/env python3
import os
import math
import yaml
import csv
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path


class PathRecorder:
    """
    Subscribes to robot odometry and records trajectory waypoints when movement threshold is met.
    Publishes nav_msgs/msg/Path and supports exporting recorded paths to YAML/CSV files.
    """

    def __init__(self,
                 enabled: bool = True,
                 min_spacing_m: float = 0.10,
                 max_points: int = 10000):
        self.enabled = enabled
        self.min_spacing_m = min_spacing_m
        self.max_points = max_points

        self.recorded_path = Path()
        self.last_pose = None

    def process_odometry(self, odom_msg):
        """
        Process incoming Odometry message and append new waypoint if spacing threshold met.
        """
        if not self.enabled or odom_msg is None:
            return None

        current_pose = odom_msg.pose.pose
        cx = current_pose.position.x
        cy = current_pose.position.y
        cz = current_pose.position.z

        # Check spacing relative to last saved waypoint
        if self.last_pose is not None:
            lx = self.last_pose.position.x
            ly = self.last_pose.position.y
            dist = math.sqrt((cx - lx) ** 2 + (cy - ly) ** 2)
            if dist < self.min_spacing_m:
                return self.recorded_path

        # Create new PoseStamped waypoint
        pose_stamped = PoseStamped()
        pose_stamped.header = odom_msg.header
        pose_stamped.pose = current_pose

        self.recorded_path.header = odom_msg.header
        self.recorded_path.poses.append(pose_stamped)
        self.last_pose = current_pose

        # Downsample / prune oldest waypoints if exceeding max limit
        if len(self.recorded_path.poses) > self.max_points:
            self.recorded_path.poses.pop(0)

        return self.recorded_path

    def clear(self):
        """Clear recorded path poses."""
        self.recorded_path.poses.clear()
        self.last_pose = None

    def save_to_yaml(self, file_path: str):
        """Save recorded trajectory to YAML file."""
        data = {
            'header': {
                'frame_id': self.recorded_path.header.frame_id,
                'num_waypoints': len(self.recorded_path.poses)
            },
            'waypoints': []
        }
        for p in self.recorded_path.poses:
            data['waypoints'].append({
                'x': float(p.pose.position.x),
                'y': float(p.pose.position.y),
                'z': float(p.pose.position.z),
                'qx': float(p.pose.orientation.x),
                'qy': float(p.pose.orientation.y),
                'qz': float(p.pose.orientation.z),
                'qw': float(p.pose.orientation.w)
            })

        os.makedirs(os.path.dirname(os.path.abspath(file_path)), exist_ok=True)
        with open(file_path, 'w') as f:
            yaml.dump(data, f)

    def save_to_csv(self, file_path: str):
        """Save recorded trajectory to CSV file."""
        os.makedirs(os.path.dirname(os.path.abspath(file_path)), exist_ok=True)
        with open(file_path, 'w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(['timestamp_sec', 'x', 'y', 'z', 'qx', 'qy', 'qz', 'qw'])
            for p in self.recorded_path.poses:
                t = p.header.stamp.sec + p.header.stamp.nanosec * 1e-9
                writer.writerow([
                    t,
                    p.pose.position.x, p.pose.position.y, p.pose.position.z,
                    p.pose.orientation.x, p.pose.orientation.y, p.pose.orientation.z, p.pose.orientation.w
                ])
