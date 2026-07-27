# Architecture Specification (`limo_person_following`)

## 1. System Pipeline Diagram

```
[ RGB Camera ] ---> PersonDetector ---> TargetTracker -\
                                                       |--> FollowController ---> SafetySupervisor ---> [ cmd_vel Output ]
[ Depth Camera ] -> DepthEstimator --------------------/                                |
                                                                                        v
[ 2D LiDAR ] ---------------------------------------------------------------------------+
                                                                                        |
[ Odometry ] -----> PathRecorder -------------------------------------------------------+
```

## 2. Component Breakdown

### 2.1 `PersonDetector`
- **Class**: `PersonDetector`
- **Responsibility**: Runs YOLO inference on RGB images using CUDA.
- **Output**: List of bounding boxes for class 0 (`person`), each containing `(x1, y1, x2, y2, confidence)`.

### 2.2 `TargetTracker`
- **Class**: `TargetTracker`
- **Responsibility**: Maintains spatial and temporal continuity for a single human target.
- **Criteria**: Initial target selected based on proximity to center, size, and valid depth. Maintains ID using IoU matching and position continuity.
- **Target Loss**: Automatically marks state as `TARGET_LOST` if no valid match is found for `target_lost_timeout_sec` (default 0.5s).

### 2.3 `DepthEstimator`
- **Class**: `DepthEstimator`
- **Responsibility**: Computes robust distance (meters) to target.
- **ROI**: Center 40-60% width, 25-70% height of bounding box.
- **Filtering**: Filters 0, NaN, out-of-bound values. Takes median of valid pixels and applies EMA smoothing ($\alpha=0.3$).

### 2.4 `FollowController`
- **Class**: `FollowController`
- **Responsibility**: Computes angular and linear velocities (`Twist`).
- **Control Rules**:
  - `angular_velocity = -K_angular * horizontal_error`
  - `linear_velocity = K_linear * (distance - desired_distance)`
  - Deadbands: `center_deadband_normalized = 0.08`, `distance_deadband_m = 0.12`
  - Safety Clamps: No automatic reverse in v1, `max_linear_velocity = 0.15 m/s`, `max_angular_velocity = 0.5 rad/s`.

### 2.5 `SafetySupervisor`
- **Class**: `SafetySupervisor`
- **Responsibility**: Enforces state machine logic and LiDAR collision checks.
- **LiDAR Guard**: Scans front sector ($\pm 25^\circ$). Stops vehicle if obstacle $< 0.45\text{ m}$.
- **States**: `INIT`, `WAITING_FOR_SENSORS`, `SEARCHING`, `TARGET_LOCKED`, `FOLLOWING`, `TARGET_LOST`, `OBSTACLE_STOP`, `SENSOR_ERROR`, `EMERGENCY_STOP`.

### 2.6 `PathRecorder`
- **Class**: `PathRecorder`
- **Responsibility**: Records odometry trajectory (`nav_msgs/msg/Path`) with downsampling (`path_minimum_spacing_m = 0.10`).

---

## 3. Configuration & Parameter Management

All parameters are specified in `config/follower.yaml` and `config/topics.yaml`, allowing real-time reconfiguration via ROS 2 parameters without recompiling.
