# LIMO Pro Environment & Hardware Survey Report

**Document Status**: Verified  
**Date**: 2026-07-24  
**Target Platform**: Agilex LIMO Pro Mobile Robot  

---

## 1. System & Hardware Specifications

| Component | Specification / Value | Notes |
| :--- | :--- | :--- |
| **OS Name** | Ubuntu 20.04.6 LTS (Focal Fossa) | Linux 5.10.120-tegra |
| **Architecture** | `aarch64` (ARM64) | NVIDIA Jetson Orin |
| **CPU** | 8-core ARM Cortex-A78AE | High performance embedded |
| **System Memory** | 7.3 GiB Total (~2.8 GiB available) | Adequate for CUDA inference |
| **Storage** | 98 GB NVMe SSD (50 GB available) | Mounted on `/` |
| **GPU / Acceleration** | NVIDIA Orin GPU | PyTorch CUDA Available: `True` |
| **CUDA / TensorRT** | PyTorch 2.1.0 (CUDA nv23.06), TensorRT 8.5.2.2 | Full GPU acceleration ready |
| **Python Version** | Python 3.8.10 | Default system Python |
| **Vision Libraries** | OpenCV 4.7.0, Torchvision 0.16.1, Ultralytics 8.3.21 | YOLOv8 / YOLO11 supported |

---

## 2. ROS Environment & Workspace

| Parameter | Value |
| :--- | :--- |
| **ROS Distribution** | ROS 2 Humble (`ROS_DISTRO=humble`) |
| **Workspace Path** | `/home/agilex/ugv_ws` |
| **Build Tool** | `colcon` |
| **Existing Packages** | `limo_base`, `limo_description`, `limo_msgs`, `ros2_astra_camera`, `ydlidar_ros2_driver`, `limo_ros2_application`, `wego`, `robot_localization` |

---

## 3. Sensor Topology & Topic Mapping

### 3.1 RGB-D Camera (`ros2_astra_camera`)
- **Hardware**: Orbbec Dabai / Dabai Pro RGB-D Camera (USB ID `2bc5:0657`)
- **Default Drivers**: `astra_camera::OBCameraNodeFactory`
- **RGB Topic**: `/camera/color/image_raw` (`sensor_msgs/msg/Image`, 640x480 @ 30fps)
- **Depth Topic**: `/camera/depth/image_raw` (`sensor_msgs/msg/Image`, 640x400 @ 30fps, 16UC1 in mm)
- **Camera Info**: `/camera/color/camera_info` (`sensor_msgs/msg/CameraInfo`)
- **Hardware Alignment**: Supported via `depth_align: true` in Orbbec driver.

### 3.2 2D LiDAR (`ydlidar_ros2_driver`)
- **Hardware**: YDLiDAR 2D Laser Scanner
- **Scan Topic**: `/scan` (`sensor_msgs/msg/LaserScan`)
- **Frame ID**: `laser_frame`
- **Angular Range**: $-180^\circ$ to $+180^\circ$

### 3.3 LIMO Base Vehicle Controller (`limo_base`)
- **Odometry Topic**: `/limo/odom` or `/odom` (`nav_msgs/msg/Odometry`)
- **CmdVel Topic (Live Drive)**: `/cmd_vel` or `/limo/cmd_vel` (`geometry_msgs/msg/Twist`)
- **Debug CmdVel Topic (Dry Run)**: `/person_follow/debug_cmd_vel` (`geometry_msgs/msg/Twist`)
- **Base Frame**: `base_link`
- **Drive Mode**: 4-wheel differential drive / Ackermann / Omnidirectional (Default: 4WD differential drive).

---

## 4. Implementation Rationale & Model Selection

1. **AI Inference Runtime**:
   - `ultralytics` YOLOv8n (or YOLO11n) running on PyTorch CUDA (`cuda:0`).
   - Rationale: Pre-installed in system Python 3.8 environment, zero installation overhead, sub-30ms inference latency on Jetson Orin.
2. **Depth Processing**:
   - ROI (40–60% width, 25–70% height of bounding box) robust median filtering to eliminate ground and leg noise.
   - Exponential Moving Average (EMA, $\alpha=0.3$) filter for smooth distance tracking.
3. **Safety Architecture**:
   - Isolated `SafetySupervisor` node controlling final command output.
   - Front sector ($\pm 25^\circ$) LiDAR distance monitoring with 0.45m emergency stop threshold.
   - Default `dry_run:=true` preventing wheel rotation during initial testing.

---

## 5. Discovered Issues & Mitigations

* **Issue 1**: `nvidia-smi` CLI command is not available on L4T Jetpack (typical for Jetson L4T).  
  *Mitigation*: Verified GPU & CUDA directly via PyTorch (`torch.cuda.is_available() == True`).
* **Issue 2**: `onnxruntime` is not installed.  
  *Mitigation*: Native PyTorch CUDA inference via `ultralytics` operates smoothly with low latency.
* **Issue 3**: `colcon` build requires properly structured `package.xml` and `setup.py` for ROS 2 Python package.  
  *Mitigation*: Built package using ament_python standards.

---

## 6. Pre-Run Safety Checklist for User

- [ ] Elevate the LIMO Pro wheels or ensure at least 2m x 2m clear test area.
- [ ] Ensure battery level is above 20%.
- [ ] Verify emergency stop functionality (Ctrl+C terminates all nodes and issues zero-velocity commands).
- [ ] Perform Dry-Run test using `/person_follow/debug_cmd_vel` before enabling `enable_motion:=true`.
