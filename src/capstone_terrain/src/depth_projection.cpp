// Copyright 2026 rescue-ugv-project
// SPDX-License-Identifier: Apache-2.0
#include "capstone_terrain/depth_projection.hpp"

#include <cmath>
#include <cstring>
#include <limits>

namespace capstone_terrain
{

bool Intrinsics::valid() const
{
  return std::isfinite(fx) && std::isfinite(fy) && std::isfinite(cx) &&
         std::isfinite(cy) && fx > 1.0 && fy > 1.0 && width > 0 && height > 0;
}

std::string toString(DepthStatus s)
{
  switch (s) {
    case DepthStatus::kOk: return "OK";
    case DepthStatus::kNoIntrinsics: return "NO_CAMERA_INFO";
    case DepthStatus::kUnsupportedEncoding: return "UNSUPPORTED_ENCODING";
    case DepthStatus::kSizeMismatch: return "BAD_PAYLOAD_SIZE";
    case DepthStatus::kResolutionMismatch: return "CAMERA_INFO_RESOLUTION_MISMATCH";
  }
  return "UNKNOWN";
}

namespace
{
enum class Unit { kMillimetreU16, kMetreF32 };
}

DepthProjectionResult projectDepthImage(
  const uint8_t * data,
  size_t data_size,
  uint32_t width,
  uint32_t height,
  uint32_t row_step,
  const std::string & encoding,
  const Intrinsics & intr,
  const DepthProjectionConfig & cfg)
{
  DepthProjectionResult out;

  if (!intr.valid()) {
    out.status = DepthStatus::kNoIntrinsics;
    return out;
  }
  if (intr.width != width || intr.height != height) {
    // Guards against pairing a depth image with the CameraInfo of another
    // stream (e.g. raw depth image + RGB-aligned CameraInfo).
    out.status = DepthStatus::kResolutionMismatch;
    return out;
  }

  Unit unit;
  size_t pixel_bytes;
  if (encoding == "16UC1" || encoding == "mono16") {
    unit = Unit::kMillimetreU16;
    pixel_bytes = 2;
  } else if (encoding == "32FC1") {
    unit = Unit::kMetreF32;
    pixel_bytes = 4;
  } else {
    out.status = DepthStatus::kUnsupportedEncoding;
    return out;
  }

  const size_t min_row_step = static_cast<size_t>(width) * pixel_bytes;
  const size_t effective_row_step = row_step > 0 ? row_step : min_row_step;
  if (effective_row_step < min_row_step ||
    data == nullptr ||
    data_size < effective_row_step * static_cast<size_t>(height))
  {
    out.status = DepthStatus::kSizeMismatch;
    return out;
  }

  const int step = cfg.subsample > 0 ? cfg.subsample : 1;
  out.points.reserve(
    (static_cast<size_t>(width) / step + 1) * (static_cast<size_t>(height) / step + 1));

  for (uint32_t v = 0; v < height; v += step) {
    const uint8_t * row = data + static_cast<size_t>(v) * effective_row_step;
    for (uint32_t u = 0; u < width; u += step) {
      ++out.considered;

      double z;
      if (unit == Unit::kMillimetreU16) {
        uint16_t raw;
        std::memcpy(&raw, row + static_cast<size_t>(u) * 2, 2);
        if (raw == 0) {            // REP-118: 0 is "no measurement"
          ++out.invalid_raw;
          continue;
        }
        z = static_cast<double>(raw) * 1e-3;   // millimetres -> metres, ONCE
      } else {
        float raw;
        std::memcpy(&raw, row + static_cast<size_t>(u) * 4, 4);
        if (!std::isfinite(raw) || raw == 0.0f) {
          ++out.invalid_raw;
          continue;
        }
        z = static_cast<double>(raw);          // already metres, no scaling
      }

      if (z < cfg.min_depth_m || z > cfg.max_depth_m) {
        ++out.out_of_range;
        continue;
      }

      const double x = (static_cast<double>(u) - intr.cx) * z / intr.fx;
      const double y = (static_cast<double>(v) - intr.cy) * z / intr.fy;
      out.points.emplace_back(
        static_cast<float>(x), static_cast<float>(y), static_cast<float>(z));
    }
  }

  return out;
}

}  // namespace capstone_terrain
