# Agilex LIMO Pro Person Following System (`limo_person_following`)

ROS 2 Humble package for human detection, tracking, depth distance estimation, proportional follow control, LiDAR safety collision prevention, and trajectory path recording on the Agilex LIMO Pro robot.

---

## 1. Features & Architecture

* **Object Detection**: Ultralytics YOLOv8n running CUDA inference on NVIDIA Jetson Orin (class 0: `person`).
* **Target Tracking**: Single target tracking with IoU and spatial/depth continuity to prevent target switching.
* **Depth Distance Estimation**: Robust median extraction over torso ROI (40-60% width, 25-70% height) with EMA filtering.
* **Proportional Follow Controller**: Computes velocity limits (`max_linear_velocity = 0.15m/s`, `max_angular_velocity = 0.5rad/s`) with deadbands and acceleration limits. Automatic reverse is disabled in v1.
* **Safety Supervisor & LiDAR Guard**: Front sector 2D LiDAR collision monitor ($<0.45\text{m}$ triggers zero-velocity emergency stop).
* **Dry-Run Mode**: Defaults to `dry_run:=true`, publishing velocity commands ONLY to `/person_follow/debug_cmd_vel`.
* **Path Recording**: Trajectory waypoints recorded to `nav_msgs/msg/Path` on `/person_follow/recorded_path`.

---

## 2. Model License & Attribution

* **Model**: Ultralytics YOLOv8n (`yolov8n.pt`)
* **License**: AGPL-3.0 / Commercial License by Ultralytics Inc.
* **Classes**: COCO dataset class 0 (`person`).

---

## 3. How to Build

Inside your ROS 2 workspace (`/home/agilex/ugv_ws`):

```bash
cd /home/agilex/ugv_ws
colcon build --packages-select limo_person_following
source install/setup.bash
```

---

## 4. How to Run

### Step 1: Run Sensor & Camera Drivers (Terminal 1)
```bash
# Terminal 1: Launch camera & lidar
ros2 launch astra_camera dabai.launch.py
ros2 launch ydlidar_ros2_driver ydlidar.launch.py
```

### Step 2: Run Dry-Run Mode (Terminal 2 - Wheel Motion DISABLED)
```bash
# Terminal 2: Dry-run test (Safely verifies detection, depth, and debug velocity output)
ros2 launch limo_person_following person_follow_dry_run.launch.py
```

Monitor debug outputs:
```bash
ros2 topic echo /person_follow/debug_cmd_vel
ros2 topic echo /person_follow/state
```

### Step 3: Run Live Drive Mode (Physical Motion ENABLED)
> [!CAUTION]
> **Ensure wheels are elevated or 2m radius is clear before executing live drive mode.**

```bash
ros2 launch limo_person_following person_follow_live.launch.py
```

---

## 5. Parameter Configuration (`config/follower.yaml`)

| Parameter | Default | Description |
| :--- | :--- | :--- |
| `desired_distance_m` | `1.20` | Target distance to maintain |
| `maximum_linear_velocity_mps` | `0.15` | Max forward speed limit |
| `maximum_angular_velocity_rps` | `0.50` | Max rotation speed limit |
| `obstacle_stop_distance_m` | `0.45` | LiDAR emergency stop threshold |
| `dry_run` | `true` | Prevent actual wheel motion |
| `enable_motion` | `false` | Enable live `/cmd_vel` output |
