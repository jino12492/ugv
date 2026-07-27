# Implementation Report (`limo_person_following`)

## 1. Project Overview

The `limo_person_following` package has been fully developed, built, and tested inside `/home/agilex/ugv_ws` for the Agilex LIMO Pro mobile robot platform running ROS 2 Humble on NVIDIA Jetson Orin.

---

## 2. Implemented Modules

1. **`person_detector.py`**:
   - Class: `PersonDetector`
   - Uses `ultralytics` YOLO model (default `yolov8n.pt`) with PyTorch CUDA acceleration (`cuda:0`).
   - Filters for class 0 (`person`) with confidence thresholding (default `0.50`).

2. **`target_tracker.py`**:
   - Class: `TargetTracker`
   - Selects primary target based on frame center proximity, bbox size, and depth range.
   - Preserves locked target ID across frames using IoU & spatial/depth continuity.
   - Enforces immediate stop upon target loss after 0.5s timeout.

3. **`depth_estimator.py`**:
   - Class: `DepthEstimator`
   - Extracts torso ROI (40-60% width, 25-70% height).
   - Computes robust median over valid depth pixels (filtering 0, NaN, and range extremes).
   - Applies Exponential Moving Average (EMA, $\alpha=0.3$) filter.

4. **`follow_controller.py`**:
   - Class: `FollowController`
   - Proportional control for linear ($v$) and angular ($\omega$) velocities.
   - Clamps max speed ($v_{max}=0.15\text{ m/s}$, $\omega_{max}=0.5\text{ rad/s}$) and accelerations.
   - Disables automatic reverse in v1.

5. **`safety_supervisor.py`**:
   - Class: `SafetySupervisor`
   - Monitors front sector ($\pm 25^\circ$) 2D LiDAR distances.
   - Triggers `OBSTACLE_STOP` state if obstacle $<0.45\text{m}$.
   - Manages state machine (`INIT`, `WAITING_FOR_SENSORS`, `SEARCHING`, `TARGET_LOCKED`, `FOLLOWING`, `TARGET_LOST`, `OBSTACLE_STOP`, `SENSOR_ERROR`, `EMERGENCY_STOP`).

6. **`path_recorder.py`**:
   - Class: `PathRecorder`
   - Subscribes to odometry, records downsampled trajectory waypoints (`path_minimum_spacing_m = 0.10`), and publishes `nav_msgs/msg/Path`. Supports YAML and CSV export.

7. **`person_follow_node.py`**:
   - Class: `PersonFollowNode`
   - Integrates all sub-modules into a ROS 2 node running at 30 Hz.
   - Visual debug overlay output on `/person_follow/debug_image`.
   - Gatekeeper mechanism enforcing dry-run mode until live launch parameters are explicitly enabled.

---

## 3. List of Package Files

```text
/home/agilex/ugv_ws/limo_person_following/
├── config/
│   ├── follower.yaml
│   └── topics.yaml
├── docs/
│   ├── environment_report.md
│   ├── topic_map.md
│   ├── architecture.md
│   ├── test_report.md
│   └── implementation_report.md
├── launch/
│   ├── person_follow_dry_run.launch.py
│   └── person_follow_live.launch.py
├── limo_person_following/
│   ├── __init__.py
│   ├── person_detector.py
│   ├── target_tracker.py
│   ├── depth_estimator.py
│   ├── follow_controller.py
│   ├── safety_supervisor.py
│   ├── path_recorder.py
│   └── person_follow_node.py
├── scripts/
│   ├── check_environment.sh
│   ├── run_dry.sh
│   └── run_live.sh
├── test/
│   ├── test_depth_estimator.py
│   ├── test_follow_controller.py
│   └── test_safety_supervisor.py
├── package.xml
├── setup.cfg
├── setup.py
└── README.md
```

---

## 4. Safety Guarantee & Next Steps

* **No Physical Wheel Motion Execution**: All code was built and validated in Dry-Run mode.
* **Ready for User Inspection**: Live drive launch file (`person_follow_live.launch.py`) is prepared and gated until you provide manual authorization to run.
