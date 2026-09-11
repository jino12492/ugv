// Copyright 2026 rescue-ugv-project
// SPDX-License-Identifier: Apache-2.0
#ifndef CAPSTONE_TERRAIN__DEPTH_PROJECTION_HPP_
#define CAPSTONE_TERRAIN__DEPTH_PROJECTION_HPP_

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include <Eigen/Core>

namespace capstone_terrain
{

/// Pinhole intrinsics for the image the depth data actually belongs to.
/// Populate this from the CameraInfo that matches the depth stream: the raw
/// depth CameraInfo and the RGB-aligned depth CameraInfo are NOT interchangeable.
struct Intrinsics
{
  double fx{0.0};
  double fy{0.0};
  double cx{0.0};
  double cy{0.0};
  uint32_t width{0};
  uint32_t height{0};
  /// true when the values came from CameraInfo.p (rectified projection matrix)
  bool from_projection_matrix{false};

  bool valid() const;
};

enum class DepthStatus
{
  kOk = 0,
  kNoIntrinsics,
  kUnsupportedEncoding,
  kSizeMismatch,
  kResolutionMismatch,
};

std::string toString(DepthStatus s);

struct DepthProjectionConfig
{
  double min_depth_m{0.10};
  double max_depth_m{4.00};
  /// Skip every Nth pixel in u and v. 1 == use every pixel.
  int subsample{2};
};

struct DepthProjectionResult
{
  DepthStatus status{DepthStatus::kOk};
  /// Points in the camera OPTICAL frame (x right, y down, z forward).
  std::vector<Eigen::Vector3f> points;
  /// Pixels examined after subsampling.
  size_t considered{0};
  /// Pixels rejected because the raw value encodes "no measurement"
  /// (0 for uint16 per REP-118, and 0/NaN/Inf for float32).
  size_t invalid_raw{0};
  /// Pixels rejected because the metric depth fell outside [min,max].
  size_t out_of_range{0};

  double valid_ratio() const
  {
    return considered == 0 ? 0.0 : static_cast<double>(points.size()) /
           static_cast<double>(considered);
  }
};

/// Convert one depth image buffer into optical-frame points.
///
/// Unit contract (REP-118), applied exactly once:
///   * "16UC1" / "mono16": uint16 millimetres, raw 0 means NO MEASUREMENT.
///   * "32FC1": float32 metres, 0 / NaN / Inf mean NO MEASUREMENT.
/// Any other encoding is rejected with kUnsupportedEncoding rather than being
/// silently reinterpreted.
///
/// The produced z is the OPTICAL-AXIS Z-depth, not the euclidean range from the
/// lens to the point. Do not conflate the two.
DepthProjectionResult projectDepthImage(
  const uint8_t * data,
  size_t data_size,
  uint32_t width,
  uint32_t height,
  uint32_t row_step,
  const std::string & encoding,
  const Intrinsics & intr,
  const DepthProjectionConfig & cfg);

}  // namespace capstone_terrain

#endif  // CAPSTONE_TERRAIN__DEPTH_PROJECTION_HPP_
