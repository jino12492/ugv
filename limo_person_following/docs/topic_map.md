# ROS 2 Topic Map for `limo_person_following`

| Topic Name | Message Type | Direction | Description |
| :--- | :--- | :--- | :--- |
| `/camera/color/image_raw` | `sensor_msgs/msg/Image` | Input | Input RGB video stream for person detection |
| `/camera/depth/image_raw` | `sensor_msgs/msg/Image` | Input | Input Aligned Depth image for target distance estimation |
| `/camera/color/camera_info` | `sensor_msgs/msg/CameraInfo` | Input | Camera calibration and intrinsic parameters |
| `/scan` | `sensor_msgs/msg/LaserScan` | Input | 2D LiDAR scan data for obstacle collision safety |
| `/limo/odom` or `/odom` | `nav_msgs/msg/Odometry` | Input | Vehicle odometry for path recording |
| `/person_follow/debug_cmd_vel` | `geometry_msgs/msg/Twist` | Output (Dry-run) | Safe velocity command output in dry-run mode |
| `/cmd_vel` or `/limo/cmd_vel` | `geometry_msgs/msg/Twist` | Output (Live) | Velocity output to LIMO motor driver (Live mode only) |
| `/person_follow/debug_image` | `sensor_msgs/msg/Image` | Output | Annotated visual feedback image with bounding boxes & target metrics |
| `/person_follow/state` | `std_msgs/msg/String` | Output | Current state machine state (`FOLLOWING`, `TARGET_LOST`, `OBSTACLE_STOP`, etc.) |
| `/person_follow/target_distance` | `std_msgs/msg/Float32` | Output | Filtered target distance in meters |
| `/person_follow/target_horizontal_error` | `std_msgs/msg/Float32` | Output | Normalized target horizontal displacement [-1.0 to 1.0] |
| `/person_follow/recorded_path` | `nav_msgs/msg/Path` | Output | Waypoint path recorded during tracking |
