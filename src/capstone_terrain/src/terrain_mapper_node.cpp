// Copyright 2026 rescue-ugv-project
// SPDX-License-Identifier: Apache-2.0
//
// terrain_mapper: one or more floor-observing RGB-D cameras -> a single local
// elevation map -> geometric traversability. See docs/interfaces.md.
//
// This node deliberately contains NO motion-command publisher. It never
// advertises /cmd_vel or any geometry_msgs/Twist topic.

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Geometry>

#include <rclcpp/rclcpp.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/msg/marker_array.hpp>

#include "capstone_terrain/depth_projection.hpp"
#include "capstone_terrain/elevation_map.hpp"
#include "capstone_terrain/traversability.hpp"

namespace capstone_terrain
{

namespace
{
rclcpp::QoS qosFromName(const std::string & name)
{
  if (name == "reliable") {
    return rclcpp::QoS(rclcpp::KeepLast(5)).reliable();
  }
  // Most RGB-D drivers publish BEST_EFFORT. A RELIABLE subscriber would simply
  // never match them, which looks like a wrong topic name.
  return rclcpp::QoS(rclcpp::KeepLast(5)).best_effort();
}
}  // namespace

/// Everything owned by one camera feeding the shared map.
///
/// Each camera keeps its OWN intrinsics, validity gate and counters. They are
/// never shared: two cameras generally have different focal lengths, different
/// usable depth ranges and different failure modes, and merging their
/// diagnostics would hide which one is broken.
struct CameraInput
{
  std::string name;
  std::string mode{"depth"};
  std::string depth_topic;
  std::string camera_info_topic;
  std::string pointcloud_topic;
  std::string input_qos{"sensor"};
  std::string camera_info_qos{"sensor"};
  bool enabled{true};
  DepthProjectionConfig proj{};

  // ---- runtime ----
  Intrinsics intrinsics{};
  bool have_intrinsics{false};
  std::string intrinsics_frame;
  rclcpp::Time intrinsics_stamp{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_input_stamp{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_input_wall{0, 0, RCL_ROS_TIME};
  /// Last stamp this camera actually contributed. Time-reversal is judged
  /// against THIS, never against the other cameras: two unsynchronised
  /// cameras interleave their frames, so a shared "last stamp" makes ordinary
  /// jitter look like a clock reset.
  rclcpp::Time last_integrated_stamp{0, 0, RCL_ROS_TIME};
  bool has_integrated{false};
  std::string last_status{"NO_INPUT"};
  std::string last_tf_error;
  std::string last_frame_id;
  bool frame_mismatch{false};
  double valid_ratio{0.0};
  size_t frames_in{0};
  size_t frames_integrated{0};
  size_t frames_dropped{0};
  size_t tf_failures{0};
  size_t inserted_last{0};

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub;
};

class TerrainMapperNode : public rclcpp::Node
{
public:
  TerrainMapperNode()
  : rclcpp::Node("terrain_mapper")
  {
    // ---- shared / legacy single-camera defaults ----
    // These stay as the top-level parameter names so every existing config and
    // launch file keeps working unchanged. With multiple cameras they become
    // the per-camera defaults.
    default_mode_ = declare_parameter<std::string>("input_mode", "depth");
    default_depth_topic_ =
      declare_parameter<std::string>("depth_topic", "/camera/depth/image_raw");
    default_info_topic_ =
      declare_parameter<std::string>("camera_info_topic", "/camera/depth/camera_info");
    default_cloud_topic_ =
      declare_parameter<std::string>("pointcloud_topic", "/camera/depth/points");
    default_input_qos_ = declare_parameter<std::string>("input_qos", "sensor");
    // Defaults to best-effort because that is the compatible-with-everything
    // choice: a BEST_EFFORT subscriber matches both BEST_EFFORT and RELIABLE
    // publishers, while a RELIABLE subscriber silently fails to match a
    // BEST_EFFORT publisher. The vendored ros2_astra_camera driver publishes
    // CameraInfo with rclcpp::QoS{1}.best_effort().
    default_info_qos_ = declare_parameter<std::string>("camera_info_qos", "sensor");
    default_proj_.min_depth_m = declare_parameter<double>("min_depth_m", 0.10);
    default_proj_.max_depth_m = declare_parameter<double>("max_depth_m", 4.00);
    default_proj_.subsample = declare_parameter<int>("depth_subsample", 2);

    map_frame_ = declare_parameter<std::string>("map_frame", "odom");
    robot_frame_ = declare_parameter<std::string>("robot_frame", "base_link");
    tf_timeout_sec_ = declare_parameter<double>("tf_timeout_sec", 0.10);
    accumulate_ = declare_parameter<bool>("accumulate", false);
    update_rate_hz_ = declare_parameter<double>("update_rate_hz", 10.0);
    camera_info_max_age_sec_ = declare_parameter<double>("camera_info_max_age_sec", 0.0);
    input_timeout_sec_ = declare_parameter<double>("input_timeout_sec", 2.0);
    // A stamp going backwards by less than this on a single camera is
    // treated as driver jitter, not as a clock reset. A bag loop or a
    // clock reset jumps by far more than this.
    time_jump_tolerance_sec_ =
      declare_parameter<double>("time_jump_tolerance_sec", 0.10);
    calibration_validated_ = declare_parameter<bool>("calibration_validated", false);

    ElevationMap::Config mcfg;
    mcfg.resolution = declare_parameter<double>("map.resolution", 0.05);
    mcfg.size_x = declare_parameter<double>("map.size_x", 3.0);
    mcfg.size_y = declare_parameter<double>("map.size_y", 2.0);
    mcfg.ttl_sec = declare_parameter<double>("map.ttl_sec", 3.0);
    mcfg.min_observations =
      static_cast<uint32_t>(declare_parameter<int>("map.min_observations", 2));
    mcfg.vertical_conflict_m = declare_parameter<double>("map.vertical_conflict_m", 0.04);
    map_.configure(mcfg);

    tcfg_.fit_radius_cells = declare_parameter<int>("terrain.fit_radius_cells", 2);
    tcfg_.min_fit_cells = declare_parameter<int>("terrain.min_fit_cells", 6);
    tcfg_.caution_slope_deg = declare_parameter<double>("terrain.caution_slope_deg", 10.0);
    tcfg_.max_slope_deg = declare_parameter<double>("terrain.max_slope_deg", 20.0);
    tcfg_.caution_roughness_m = declare_parameter<double>("terrain.caution_roughness_m", 0.010);
    tcfg_.max_roughness_m = declare_parameter<double>("terrain.max_roughness_m", 0.025);
    tcfg_.caution_step_m = declare_parameter<double>("terrain.caution_step_m", 0.020);
    tcfg_.max_step_m = declare_parameter<double>("terrain.max_step_m", 0.040);
    tcfg_.inflation_radius_m = declare_parameter<double>("terrain.inflation_radius_m", 0.0);
    tcfg_.footprint_validated = declare_parameter<bool>("terrain.footprint_validated", false);

    // ---- which cameras feed this map ----
    const auto names =
      declare_parameter<std::vector<std::string>>("cameras", std::vector<std::string>{});
    if (names.empty()) {
      cameras_.push_back(makeCamera("", /*legacy=*/true));
    } else {
      for (const auto & n : names) {
        cameras_.push_back(makeCamera(n, /*legacy=*/false));
      }
    }

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    points_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/terrain/points_filtered", 1);
    elevation_pub_ =
      create_publisher<sensor_msgs::msg::PointCloud2>("/terrain/elevation_cloud", 1);
    grid_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>("/terrain/traversability", 1);
    marker_pub_ =
      create_publisher<visualization_msgs::msg::MarkerArray>("/terrain/debug_markers", 1);
    diag_pub_ =
      create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/terrain/diagnostics", 1);

    for (auto & cam : cameras_) {
      subscribe(cam);
    }

    // With more than one ACTIVE camera, clearing the map on every incoming
    // frame would delete the other camera's contribution before it could be
    // used. Such runs therefore always accumulate, and freshness is governed by
    // map.ttl_sec instead. A camera that is configured but disabled must not
    // count: leaving one camera enabled has to behave like a single-camera run.
    size_t active = 0;
    for (const auto & cam : cameras_) {
      if (cam->enabled) {
        ++active;
      }
    }
    single_frame_clear_ = !accumulate_ && active <= 1;
    if (!accumulate_ && active > 1) {
      RCLCPP_WARN(
        get_logger(),
        "accumulate:=false with %zu active cameras: per-frame clearing is "
        "disabled so the cameras can be fused. Map freshness is governed by "
        "map.ttl_sec (%.2f s).",
        active, mcfg.ttl_sec);
    }

    const double period = update_rate_hz_ > 0.0 ? 1.0 / update_rate_hz_ : 0.1;
    publish_timer_ = create_wall_timer(
      std::chrono::duration<double>(period),
      std::bind(&TerrainMapperNode::onPublishTimer, this));

    RCLCPP_INFO(
      get_logger(),
      "terrain_mapper up: %zu camera(s), map_frame=%s accumulate=%s "
      "grid=%dx%d @ %.3f m, calibration_validated=%s",
      cameras_.size(), map_frame_.c_str(), accumulate_ ? "true" : "false",
      map_.nx(), map_.ny(), map_.resolution(),
      calibration_validated_ ? "true" : "false");
    for (const auto & cam : cameras_) {
      RCLCPP_INFO(
        get_logger(), "  camera '%s': mode=%s enabled=%s topic=%s range=[%.2f, %.2f] m",
        cam->name.c_str(), cam->mode.c_str(), cam->enabled ? "true" : "false",
        (cam->mode == "pointcloud" ? cam->pointcloud_topic : cam->depth_topic).c_str(),
        cam->proj.min_depth_m, cam->proj.max_depth_m);
    }
    if (!calibration_validated_) {
      RCLCPP_WARN(
        get_logger(),
        "camera mount is UNCALIBRATED (calibration_validated:=false). Output is for "
        "development only and must not be read as a real-world safety decision.");
    }
    if (cameras_.size() > 1 && !calibration_validated_) {
      RCLCPP_WARN(
        get_logger(),
        "fusing %zu cameras into one map while the mounts are UNCALIBRATED: a "
        "relative extrinsic error shows up as a fake step where the two "
        "coverages overlap. Verify the overlap on flat ground first.",
        cameras_.size());
    }
    if (!tcfg_.footprint_validated) {
      RCLCPP_WARN(
        get_logger(),
        "robot footprint is NOT validated; /terrain/traversability is a per-cell "
        "geometric result, not a footprint-aware traversability decision.");
    }
  }

private:
  // ------------------------------------------------------------------
  std::string key(const std::string & name, const std::string & field, bool legacy) const
  {
    return legacy ? field : name + "." + field;
  }

  std::shared_ptr<CameraInput> makeCamera(const std::string & name, bool legacy)
  {
    auto cam = std::make_shared<CameraInput>();
    cam->name = legacy ? "camera" : name;

    if (legacy) {
      cam->mode = default_mode_;
      cam->depth_topic = default_depth_topic_;
      cam->camera_info_topic = default_info_topic_;
      cam->pointcloud_topic = default_cloud_topic_;
      cam->input_qos = default_input_qos_;
      cam->camera_info_qos = default_info_qos_;
      cam->proj = default_proj_;
      cam->enabled = true;
      return cam;
    }

    // Per-camera values fall back to the top-level ones when unset.
    cam->mode = declare_parameter<std::string>(key(name, "input_mode", false), default_mode_);
    cam->depth_topic =
      declare_parameter<std::string>(key(name, "depth_topic", false), default_depth_topic_);
    cam->camera_info_topic =
      declare_parameter<std::string>(key(name, "camera_info_topic", false), default_info_topic_);
    cam->pointcloud_topic =
      declare_parameter<std::string>(key(name, "pointcloud_topic", false), default_cloud_topic_);
    cam->input_qos =
      declare_parameter<std::string>(key(name, "input_qos", false), default_input_qos_);
    cam->camera_info_qos =
      declare_parameter<std::string>(key(name, "camera_info_qos", false), default_info_qos_);
    cam->enabled = declare_parameter<bool>(key(name, "enabled", false), true);
    cam->proj.min_depth_m =
      declare_parameter<double>(key(name, "min_depth_m", false), default_proj_.min_depth_m);
    cam->proj.max_depth_m =
      declare_parameter<double>(key(name, "max_depth_m", false), default_proj_.max_depth_m);
    cam->proj.subsample =
      declare_parameter<int>(key(name, "depth_subsample", false), default_proj_.subsample);
    return cam;
  }

  void subscribe(const std::shared_ptr<CameraInput> & cam)
  {
    if (!cam->enabled) {
      cam->last_status = "DISABLED";
      RCLCPP_INFO(get_logger(), "camera '%s' is disabled", cam->name.c_str());
      return;
    }
    const auto qos = qosFromName(cam->input_qos);
    if (cam->mode == "pointcloud") {
      cam->cloud_sub = create_subscription<sensor_msgs::msg::PointCloud2>(
        cam->pointcloud_topic, qos,
        [this, cam](const sensor_msgs::msg::PointCloud2::SharedPtr msg) {onCloud(cam, msg);});
    } else if (cam->mode == "depth") {
      cam->depth_sub = create_subscription<sensor_msgs::msg::Image>(
        cam->depth_topic, qos,
        [this, cam](const sensor_msgs::msg::Image::SharedPtr msg) {onDepth(cam, msg);});
      // CameraInfo is cached rather than time-synchronised: some drivers
      // publish it far more slowly than the depth stream, and dropping every
      // unmatched depth frame would stall the map.
      cam->info_sub = create_subscription<sensor_msgs::msg::CameraInfo>(
        cam->camera_info_topic, qosFromName(cam->camera_info_qos),
        [this, cam](const sensor_msgs::msg::CameraInfo::SharedPtr msg) {
          onCameraInfo(cam, msg);
        });
    } else {
      RCLCPP_ERROR(
        get_logger(), "camera '%s': unsupported input_mode '%s' (expected depth|pointcloud)",
        cam->name.c_str(), cam->mode.c_str());
      cam->last_status = "BAD_INPUT_MODE";
    }
  }

  // ------------------------------------------------------------------
  void onCameraInfo(
    const std::shared_ptr<CameraInput> & cam,
    const sensor_msgs::msg::CameraInfo::SharedPtr msg)
  {
    Intrinsics in;
    // Prefer the rectified projection matrix when the driver provides one;
    // fall back to K. Mixing these up silently mis-scales every point.
    if (msg->p[0] > 1.0 && msg->p[5] > 1.0) {
      in.fx = msg->p[0]; in.fy = msg->p[5];
      in.cx = msg->p[2]; in.cy = msg->p[6];
      in.from_projection_matrix = true;
    } else {
      in.fx = msg->k[0]; in.fy = msg->k[4];
      in.cx = msg->k[2]; in.cy = msg->k[5];
      in.from_projection_matrix = false;
    }
    in.width = msg->width;
    in.height = msg->height;
    if (!in.valid()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "camera '%s': CameraInfo on %s is not usable (fx=%.3f fy=%.3f %ux%u)",
        cam->name.c_str(), cam->camera_info_topic.c_str(), in.fx, in.fy, in.width, in.height);
      return;
    }
    cam->intrinsics = in;
    cam->intrinsics_frame = msg->header.frame_id;
    cam->intrinsics_stamp = rclcpp::Time(msg->header.stamp);
    cam->have_intrinsics = true;
  }

  void onDepth(
    const std::shared_ptr<CameraInput> & cam,
    const sensor_msgs::msg::Image::SharedPtr msg)
  {
    ++cam->frames_in;
    cam->last_input_stamp = rclcpp::Time(msg->header.stamp, RCL_ROS_TIME);
    cam->last_input_wall = now();
    cam->last_frame_id = msg->header.frame_id;

    if (!cam->have_intrinsics) {
      cam->last_status = "NO_CAMERA_INFO";
      ++cam->frames_dropped;
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "camera '%s': no valid CameraInfo on %s yet; depth frames are being dropped. "
        "Refusing to invent a focal length.",
        cam->name.c_str(), cam->camera_info_topic.c_str());
      return;
    }
    if (camera_info_max_age_sec_ > 0.0) {
      const double age = std::abs((cam->last_input_stamp - cam->intrinsics_stamp).seconds());
      if (age > camera_info_max_age_sec_) {
        cam->last_status = "CAMERA_INFO_STALE";
        ++cam->frames_dropped;
        return;
      }
    }

    // Catches the raw-depth / RGB-aligned-depth mixup: the driver stamps the
    // depth image and its CameraInfo with the same frame, so a mismatch means
    // we are pairing two different streams.
    if (!cam->intrinsics_frame.empty() && cam->intrinsics_frame != msg->header.frame_id) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "camera '%s': depth frame_id '%s' != CameraInfo frame_id '%s'. Probably two "
        "different streams (raw depth vs RGB-aligned depth).",
        cam->name.c_str(), msg->header.frame_id.c_str(), cam->intrinsics_frame.c_str());
      cam->frame_mismatch = true;
    } else {
      cam->frame_mismatch = false;
    }

    const auto result = projectDepthImage(
      msg->data.data(), msg->data.size(), msg->width, msg->height, msg->step,
      msg->encoding, cam->intrinsics, cam->proj);

    if (result.status != DepthStatus::kOk) {
      cam->last_status = toString(result.status);
      ++cam->frames_dropped;
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "camera '%s': depth frame rejected: %s (encoding='%s' %ux%u, CameraInfo %ux%u)",
        cam->name.c_str(), cam->last_status.c_str(), msg->encoding.c_str(),
        msg->width, msg->height, cam->intrinsics.width, cam->intrinsics.height);
      return;
    }

    cam->valid_ratio = result.valid_ratio();
    integrate(cam, result.points, msg->header.frame_id, cam->last_input_stamp);
  }

  void onCloud(
    const std::shared_ptr<CameraInput> & cam,
    const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    ++cam->frames_in;
    cam->last_input_stamp = rclcpp::Time(msg->header.stamp, RCL_ROS_TIME);
    cam->last_input_wall = now();
    cam->last_frame_id = msg->header.frame_id;

    std::vector<Eigen::Vector3f> pts;
    pts.reserve(msg->width * msg->height / std::max(1, cam->proj.subsample));

    sensor_msgs::PointCloud2ConstIterator<float> it_x(*msg, "x");
    sensor_msgs::PointCloud2ConstIterator<float> it_y(*msg, "y");
    sensor_msgs::PointCloud2ConstIterator<float> it_z(*msg, "z");
    size_t considered = 0;
    size_t i = 0;
    const int stride = std::max(1, cam->proj.subsample);
    for (; it_x != it_x.end(); ++it_x, ++it_y, ++it_z, ++i) {
      if (static_cast<int>(i % stride) != 0) {
        continue;
      }
      ++considered;
      const float x = *it_x, y = *it_y, z = *it_z;
      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
        continue;
      }
      // The range gate here uses the euclidean distance from the sensor
      // origin, which is a different quantity from the optical Z-depth used
      // in depth mode.
      const double range = std::sqrt(
        static_cast<double>(x) * x + static_cast<double>(y) * y +
        static_cast<double>(z) * z);
      if (range < cam->proj.min_depth_m || range > cam->proj.max_depth_m) {
        continue;
      }
      pts.emplace_back(x, y, z);
    }
    cam->valid_ratio = considered == 0 ? 0.0 :
      static_cast<double>(pts.size()) / static_cast<double>(considered);

    integrate(cam, pts, msg->header.frame_id, cam->last_input_stamp);
  }

  // ------------------------------------------------------------------
  void integrate(
    const std::shared_ptr<CameraInput> & cam,
    const std::vector<Eigen::Vector3f> & sensor_points,
    const std::string & sensor_frame,
    const rclcpp::Time & stamp)
  {
    if (sensor_frame.empty()) {
      cam->last_status = "EMPTY_FRAME_ID";
      ++cam->frames_dropped;
      return;
    }

    // Bag loop / clock reset: never carry an old map across a jump backwards
    // in time. Judged PER CAMERA, because with several unsynchronised cameras
    // the frames interleave and a shared comparison turns a few milliseconds
    // of ordinary jitter into a constant map wipe. A real clock reset moves
    // every stream by far more than the tolerance.
    if (cam->has_integrated) {
      const double delta = (stamp - cam->last_integrated_stamp).seconds();
      if (delta < -time_jump_tolerance_sec_) {
        RCLCPP_WARN(
          get_logger(),
          "camera '%s': time went backwards by %.3f s (%.3f -> %.3f); "
          "clearing the whole map",
          cam->name.c_str(), -delta,
          cam->last_integrated_stamp.seconds(), stamp.seconds());
        map_.clear();
        ++time_resets_;
        // The map is shared, so a reset invalidates every camera's history.
        for (auto & other : cameras_) {
          other->has_integrated = false;
        }
        have_last_integrated_ = false;
      }
    }

    // TF must be looked up AT THE MEASUREMENT TIME, not at "now": on a moving
    // robot the latest transform belongs to a different pose.
    geometry_msgs::msg::TransformStamped tf_msg;
    try {
      tf_msg = tf_buffer_->lookupTransform(
        map_frame_, sensor_frame, stamp, tf2::durationFromSec(tf_timeout_sec_));
    } catch (const tf2::TransformException & ex) {
      cam->last_status = "TF_UNAVAILABLE";
      cam->last_tf_error = ex.what();
      ++cam->tf_failures;
      ++cam->frames_dropped;
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "camera '%s': dropping frame, no transform %s <- %s at t=%.3f (%s). "
        "Not substituting identity.",
        cam->name.c_str(), map_frame_.c_str(), sensor_frame.c_str(),
        stamp.seconds(), ex.what());
      return;
    }

    const Eigen::Isometry3d map_from_sensor = tf2::transformToEigen(tf_msg);

    if (single_frame_clear_) {
      map_.clear();
    }

    // Keep the window on the robot when we can; otherwise centre it on the
    // sensor. Either way the grid stays in the gravity-aligned map frame.
    double cx = map_from_sensor.translation().x();
    double cy = map_from_sensor.translation().y();
    try {
      const auto robot_tf = tf_buffer_->lookupTransform(
        map_frame_, robot_frame_, stamp, tf2::durationFromSec(tf_timeout_sec_));
      cx = robot_tf.transform.translation.x;
      cy = robot_tf.transform.translation.y;
      have_robot_tf_ = true;
    } catch (const tf2::TransformException &) {
      have_robot_tf_ = false;
    }
    map_.recenter(cx, cy);

    const double t = stamp.seconds();
    size_t inserted = 0;

    // Hot loop: this runs once per point, up to a few hundred thousand times a
    // second. Two things it deliberately does NOT do:
    //  * It transforms in float. The transform itself is computed in double;
    //    only the per-point multiply is float, which is far more precision
    //    than metre-scale coordinates and a 5 cm grid can use.
    //  * It only fills the debug cloud when something is actually subscribed
    //    to it. Building that vector every frame for nobody was pure waste.
    const Eigen::Matrix3f rot = map_from_sensor.linear().cast<float>();
    const Eigen::Vector3f trans = map_from_sensor.translation().cast<float>();
    const bool want_points = points_pub_->get_subscription_count() > 0;

    transformed_.clear();
    if (want_points) {
      transformed_.reserve(sensor_points.size());
    }
    for (const auto & p : sensor_points) {
      const Eigen::Vector3f w = rot * p + trans;
      if (want_points) {
        transformed_.push_back(w);
      }
      if (map_.addPoint(w.x(), w.y(), w.z(), t)) {
        ++inserted;
      }
    }

    cam->inserted_last = inserted;
    cam->last_status = "OK";
    ++cam->frames_integrated;
    cam->last_integrated_stamp = stamp;
    cam->has_integrated = true;
    // The shared reference time is the NEWEST measurement any camera has
    // contributed, so a camera that lags does not drag the map's age backwards.
    if (!have_last_integrated_ || stamp > last_integrated_stamp_) {
      last_integrated_stamp_ = stamp;
    }
    have_last_integrated_ = true;
    publishPoints(transformed_, stamp);
  }

  // ------------------------------------------------------------------
  void onPublishTimer()
  {
    const rclcpp::Time tnow = now();
    // Reference time for ageing: the last measurement we accepted, so that a
    // dead input stream ages the map out instead of freezing it as "fresh".
    const double ref = have_last_integrated_ ?
      std::max(last_integrated_stamp_.seconds(), tnow.seconds()) : tnow.seconds();

    total_expired_ += map_.expire(ref);

    const auto analysis = analyse(map_, tcfg_, ref);
    publishGrid(analysis, tnow);
    publishElevationCloud(analysis, tnow);
    publishMarkers(analysis, tnow);
    publishDiagnostics(analysis, tnow);
  }

  /// Publish the points of the frame that was just integrated.
  ///
  /// With several cameras this topic carries ONE camera's points per message,
  /// alternating between them, not a merged cloud. It is a debug view of what
  /// entered the map, not the map itself; the map is /terrain/elevation_cloud.
  void publishPoints(const std::vector<Eigen::Vector3f> & pts, const rclcpp::Time & stamp)
  {
    if (points_pub_->get_subscription_count() == 0) {
      return;
    }
    sensor_msgs::msg::PointCloud2 msg;
    msg.header.frame_id = map_frame_;
    msg.header.stamp = stamp;   // the MEASUREMENT time, not now()
    sensor_msgs::PointCloud2Modifier mod(msg);
    mod.setPointCloud2FieldsByString(1, "xyz");
    mod.resize(pts.size());
    sensor_msgs::PointCloud2Iterator<float> ix(msg, "x"), iy(msg, "y"), iz(msg, "z");
    for (const auto & p : pts) {
      *ix = p.x(); *iy = p.y(); *iz = p.z();
      ++ix; ++iy; ++iz;
    }
    points_pub_->publish(msg);
  }

  void publishGrid(const TerrainAnalysis & a, const rclcpp::Time & tnow)
  {
    nav_msgs::msg::OccupancyGrid g;
    g.header.frame_id = map_frame_;
    g.header.stamp = tnow;   // publication time; see /terrain/diagnostics for
                             // the last MEASUREMENT time.
    g.info.resolution = static_cast<float>(map_.resolution());
    g.info.width = static_cast<uint32_t>(a.nx);
    g.info.height = static_cast<uint32_t>(a.ny);
    g.info.origin.position.x = map_.originX();
    g.info.origin.position.y = map_.originY();
    g.info.origin.orientation.w = 1.0;
    g.data.resize(a.status.size());
    for (size_t i = 0; i < a.status.size(); ++i) {
      g.data[i] = toOccupancy(a.status[i]);
    }
    grid_pub_->publish(g);
  }

  void publishElevationCloud(const TerrainAnalysis & a, const rclcpp::Time & tnow)
  {
    if (elevation_pub_->get_subscription_count() == 0) {
      return;
    }
    // grid_map_msgs is not a dependency of this package, so the elevation map
    // is published as a one-point-per-observed-cell cloud carrying every layer
    // as a field. RViz can colour by any of them directly.
    std::vector<size_t> idx;
    idx.reserve(a.status.size());
    for (size_t i = 0; i < a.status.size(); ++i) {
      if (std::isfinite(a.height[i])) {
        idx.push_back(i);
      }
    }

    sensor_msgs::msg::PointCloud2 msg;
    msg.header.frame_id = map_frame_;
    msg.header.stamp = tnow;
    sensor_msgs::PointCloud2Modifier mod(msg);
    mod.setPointCloud2Fields(
      8,
      "x", 1, sensor_msgs::msg::PointField::FLOAT32,
      "y", 1, sensor_msgs::msg::PointField::FLOAT32,
      "z", 1, sensor_msgs::msg::PointField::FLOAT32,
      "slope_deg", 1, sensor_msgs::msg::PointField::FLOAT32,
      "roughness_m", 1, sensor_msgs::msg::PointField::FLOAT32,
      "step_m", 1, sensor_msgs::msg::PointField::FLOAT32,
      "age_sec", 1, sensor_msgs::msg::PointField::FLOAT32,
      "status", 1, sensor_msgs::msg::PointField::FLOAT32);
    mod.resize(idx.size());

    sensor_msgs::PointCloud2Iterator<float> ix(msg, "x"), iy(msg, "y"), iz(msg, "z");
    sensor_msgs::PointCloud2Iterator<float> isl(msg, "slope_deg");
    sensor_msgs::PointCloud2Iterator<float> iro(msg, "roughness_m");
    sensor_msgs::PointCloud2Iterator<float> ist(msg, "step_m");
    sensor_msgs::PointCloud2Iterator<float> iag(msg, "age_sec");
    sensor_msgs::PointCloud2Iterator<float> ista(msg, "status");
    for (size_t k : idx) {
      const int iyc = static_cast<int>(k / a.nx);
      const int ixc = static_cast<int>(k % a.nx);
      *ix = static_cast<float>(map_.cellCenterX(ixc));
      *iy = static_cast<float>(map_.cellCenterY(iyc));
      *iz = a.height[k];
      *isl = a.slope_deg[k];
      *iro = a.roughness_m[k];
      *ist = a.step_m[k];
      *iag = a.age_sec[k];
      *ista = static_cast<float>(static_cast<int>(a.status[k]));
      ++ix; ++iy; ++iz; ++isl; ++iro; ++ist; ++iag; ++ista;
    }
    elevation_pub_->publish(msg);
  }

  void publishMarkers(const TerrainAnalysis & a, const rclcpp::Time & tnow)
  {
    if (marker_pub_->get_subscription_count() == 0) {
      return;
    }
    visualization_msgs::msg::MarkerArray arr;
    visualization_msgs::msg::Marker m;
    m.header.frame_id = map_frame_;
    m.header.stamp = tnow;
    m.ns = "terrain_unknown";
    m.id = 0;
    m.type = visualization_msgs::msg::Marker::CUBE_LIST;
    m.action = visualization_msgs::msg::Marker::ADD;
    m.pose.orientation.w = 1.0;
    m.scale.x = m.scale.y = map_.resolution();
    m.scale.z = 0.005;
    m.color.r = 0.4f; m.color.g = 0.4f; m.color.b = 0.4f; m.color.a = 0.35f;
    for (size_t k = 0; k < a.status.size(); ++k) {
      if (a.status[k] != TerrainStatus::kUnknown) {
        continue;
      }
      geometry_msgs::msg::Point p;
      p.x = map_.cellCenterX(static_cast<int>(k % a.nx));
      p.y = map_.cellCenterY(static_cast<int>(k / a.nx));
      p.z = 0.0;
      m.points.push_back(p);
    }
    arr.markers.push_back(m);
    marker_pub_->publish(arr);
  }

  void publishDiagnostics(const TerrainAnalysis & a, const rclcpp::Time & tnow)
  {
    using diagnostic_msgs::msg::DiagnosticStatus;
    diagnostic_msgs::msg::DiagnosticArray arr;
    arr.header.stamp = tnow;

    auto kvOf = [](const std::string & k, const std::string & v) {
        diagnostic_msgs::msg::KeyValue e; e.key = k; e.value = v; return e;
      };

    // ---- aggregate status, first in the array so existing readers keep
    // ---- working against status[0] ----
    DiagnosticStatus agg;
    agg.name = "terrain_mapper";
    agg.hardware_id = "terrain";

    size_t total_in = 0, total_integrated = 0, total_dropped = 0, total_tf_fail = 0;
    size_t total_inserted = 0;
    bool any_fresh = false;
    bool any_ok = false;
    double best_valid_ratio = 0.0;
    std::string worst_status = "NO_INPUT";
    double min_since_input = std::numeric_limits<double>::infinity();

    for (const auto & cam : cameras_) {
      total_in += cam->frames_in;
      total_integrated += cam->frames_integrated;
      total_dropped += cam->frames_dropped;
      total_tf_fail += cam->tf_failures;
      total_inserted += cam->inserted_last;
      best_valid_ratio = std::max(best_valid_ratio, cam->valid_ratio);
      const double since = cam->last_input_wall.nanoseconds() == 0 ?
        std::numeric_limits<double>::infinity() : (tnow - cam->last_input_wall).seconds();
      min_since_input = std::min(min_since_input, since);
      if (since <= input_timeout_sec_) {
        any_fresh = true;
      }
      if (cam->last_status == "OK") {
        any_ok = true;
      } else if (cam->enabled) {
        worst_status = cam->last_status;
      }
    }
    const bool input_stale = !any_fresh;

    agg.values.push_back(kvOf("cameras", std::to_string(cameras_.size())));
    {
      size_t n_active = 0;
      for (const auto & cam : cameras_) {
        if (cam->enabled) {++n_active;}
      }
      agg.values.push_back(kvOf("cameras_active", std::to_string(n_active)));
    }
    {
      std::string names;
      for (const auto & cam : cameras_) {
        names += (names.empty() ? "" : ",") + cam->name;
      }
      agg.values.push_back(kvOf("camera_names", names));
    }
    // Kept for single-camera compatibility: mirrors the only camera's values.
    agg.values.push_back(kvOf("input_mode", cameras_.front()->mode));
    agg.values.push_back(kvOf("last_status", any_ok ? "OK" : worst_status));
    agg.values.push_back(kvOf("input_stale", input_stale ? "true" : "false"));
    agg.values.push_back(kvOf("seconds_since_input", std::to_string(min_since_input)));
    agg.values.push_back(
      kvOf(
        "last_measurement_stamp_sec",
        std::to_string(have_last_integrated_ ? last_integrated_stamp_.seconds() : 0.0)));
    agg.values.push_back(kvOf("publish_stamp_sec", std::to_string(tnow.seconds())));
    agg.values.push_back(kvOf("frames_received", std::to_string(total_in)));
    agg.values.push_back(kvOf("frames_integrated", std::to_string(total_integrated)));
    agg.values.push_back(kvOf("frames_dropped", std::to_string(total_dropped)));
    agg.values.push_back(kvOf("tf_failures", std::to_string(total_tf_fail)));
    agg.values.push_back(kvOf("time_resets", std::to_string(time_resets_)));
    agg.values.push_back(
      kvOf("time_jump_tolerance_sec", std::to_string(time_jump_tolerance_sec_)));
    agg.values.push_back(kvOf("valid_point_ratio", std::to_string(best_valid_ratio)));
    agg.values.push_back(kvOf("points_inserted_last_frame", std::to_string(total_inserted)));
    agg.values.push_back(kvOf("cells_observed", std::to_string(map_.observedCount())));
    agg.values.push_back(kvOf("cells_expired_total", std::to_string(total_expired_)));
    agg.values.push_back(kvOf("cells_clear", std::to_string(a.count(TerrainStatus::kClear))));
    agg.values.push_back(kvOf("cells_caution", std::to_string(a.count(TerrainStatus::kCaution))));
    agg.values.push_back(kvOf("cells_blocked", std::to_string(a.count(TerrainStatus::kBlocked))));
    agg.values.push_back(kvOf("cells_unknown", std::to_string(a.count(TerrainStatus::kUnknown))));
    agg.values.push_back(kvOf("accumulate", accumulate_ ? "true" : "false"));
    agg.values.push_back(
      kvOf("single_frame_clear", single_frame_clear_ ? "true" : "false"));
    agg.values.push_back(kvOf("robot_tf_available", have_robot_tf_ ? "true" : "false"));
    agg.values.push_back(
      kvOf(
        "camera_info_source",
        cameras_.front()->have_intrinsics ?
        (cameras_.front()->intrinsics.from_projection_matrix ? "CameraInfo.P" : "CameraInfo.K") :
        "NONE"));
    agg.values.push_back(kvOf("camera_info_qos", cameras_.front()->camera_info_qos));
    agg.values.push_back(
      kvOf(
        "depth_camerainfo_frame_match",
        cameras_.front()->frame_mismatch ? "MISMATCH" : "ok"));
    agg.values.push_back(kvOf("camera_info_frame", cameras_.front()->intrinsics_frame));
    agg.values.push_back(
      kvOf("mount_calibration", calibration_validated_ ? "VALIDATED" : "UNCALIBRATED"));
    agg.values.push_back(
      kvOf("footprint", tcfg_.footprint_validated ? "VALIDATED" : "NOT_VALIDATED"));
    if (cameras_.size() > 1) {
      agg.values.push_back(
        kvOf(
          "multi_camera_extrinsics",
          calibration_validated_ ? "VALIDATED" : "NOT_VALIDATED"));
    }
    if (!cameras_.front()->last_tf_error.empty()) {
      agg.values.push_back(kvOf("last_tf_error", cameras_.front()->last_tf_error));
    }

    if (input_stale) {
      agg.level = DiagnosticStatus::WARN;
      agg.message = "no input for " + std::to_string(min_since_input) + " s";
    } else if (!any_ok) {
      agg.level = DiagnosticStatus::WARN;
      agg.message = worst_status;
    } else if (!calibration_validated_ || !tcfg_.footprint_validated) {
      agg.level = DiagnosticStatus::WARN;
      agg.message = "running, but mount calibration and/or footprint is not validated";
    } else {
      agg.level = DiagnosticStatus::OK;
      agg.message = "ok";
    }
    arr.status.push_back(agg);

    // ---- one status per camera, so a single broken camera is identifiable ----
    for (const auto & cam : cameras_) {
      DiagnosticStatus st;
      st.name = "terrain_mapper: " + cam->name;
      st.hardware_id = cam->name;
      const double since = cam->last_input_wall.nanoseconds() == 0 ?
        std::numeric_limits<double>::infinity() : (tnow - cam->last_input_wall).seconds();
      const bool stale = since > input_timeout_sec_;

      st.values.push_back(kvOf("enabled", cam->enabled ? "true" : "false"));
      st.values.push_back(kvOf("input_mode", cam->mode));
      st.values.push_back(
        kvOf("topic", cam->mode == "pointcloud" ? cam->pointcloud_topic : cam->depth_topic));
      st.values.push_back(kvOf("last_status", cam->last_status));
      st.values.push_back(kvOf("input_stale", stale ? "true" : "false"));
      st.values.push_back(kvOf("seconds_since_input", std::to_string(since)));
      st.values.push_back(kvOf("frames_received", std::to_string(cam->frames_in)));
      st.values.push_back(kvOf("frames_integrated", std::to_string(cam->frames_integrated)));
      st.values.push_back(kvOf("frames_dropped", std::to_string(cam->frames_dropped)));
      st.values.push_back(kvOf("tf_failures", std::to_string(cam->tf_failures)));
      st.values.push_back(kvOf("valid_point_ratio", std::to_string(cam->valid_ratio)));
      st.values.push_back(kvOf("points_inserted_last_frame", std::to_string(cam->inserted_last)));
      st.values.push_back(kvOf("sensor_frame", cam->last_frame_id));
      st.values.push_back(kvOf("camera_info_frame", cam->intrinsics_frame));
      st.values.push_back(
        kvOf(
          "camera_info_source",
          cam->have_intrinsics ?
          (cam->intrinsics.from_projection_matrix ? "CameraInfo.P" : "CameraInfo.K") : "NONE"));
      st.values.push_back(
        kvOf("depth_camerainfo_frame_match", cam->frame_mismatch ? "MISMATCH" : "ok"));
      st.values.push_back(
        kvOf(
          "range_gate_m",
          std::to_string(cam->proj.min_depth_m) + ".." + std::to_string(cam->proj.max_depth_m)));
      if (!cam->last_tf_error.empty()) {
        st.values.push_back(kvOf("last_tf_error", cam->last_tf_error));
      }

      if (!cam->enabled) {
        st.level = DiagnosticStatus::OK;
        st.message = "DISABLED";
      } else if (stale) {
        st.level = DiagnosticStatus::WARN;
        st.message = "no input for " + std::to_string(since) + " s";
      } else if (cam->last_status != "OK") {
        st.level = DiagnosticStatus::WARN;
        st.message = cam->last_status;
      } else {
        st.level = DiagnosticStatus::OK;
        st.message = "ok";
      }
      arr.status.push_back(st);
    }

    diag_pub_->publish(arr);
  }

  // ---- config ----
  std::string default_mode_, default_depth_topic_, default_info_topic_;
  std::string default_cloud_topic_, default_input_qos_, default_info_qos_;
  DepthProjectionConfig default_proj_{};
  std::string map_frame_, robot_frame_;
  double tf_timeout_sec_{0.1};
  bool accumulate_{false};
  bool single_frame_clear_{true};
  double update_rate_hz_{10.0};
  double camera_info_max_age_sec_{0.0};
  double input_timeout_sec_{2.0};
  double time_jump_tolerance_sec_{0.10};
  bool calibration_validated_{false};
  TraversabilityConfig tcfg_{};

  // ---- state ----
  ElevationMap map_;
  std::vector<std::shared_ptr<CameraInput>> cameras_;
  rclcpp::Time last_integrated_stamp_{0, 0, RCL_ROS_TIME};
  bool have_last_integrated_{false};
  bool have_robot_tf_{false};
  size_t time_resets_{0};
  size_t total_expired_{0};
  std::vector<Eigen::Vector3f> transformed_;

  // ---- ros ----
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr points_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr elevation_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub_;
  rclcpp::TimerBase::SharedPtr publish_timer_;
};

}  // namespace capstone_terrain

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<capstone_terrain::TerrainMapperNode>());
  rclcpp::shutdown();
  return 0;
}
