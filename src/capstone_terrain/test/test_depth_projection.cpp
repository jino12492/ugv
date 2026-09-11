// Copyright 2026 rescue-ugv-project
// SPDX-License-Identifier: Apache-2.0
#include <cmath>
#include <cstring>
#include <limits>
#include <vector>

#include <gtest/gtest.h>

#include "capstone_terrain/depth_projection.hpp"

using capstone_terrain::DepthProjectionConfig;
using capstone_terrain::DepthStatus;
using capstone_terrain::Intrinsics;
using capstone_terrain::projectDepthImage;

namespace
{
Intrinsics makeIntrinsics(uint32_t w = 8, uint32_t h = 6)
{
  Intrinsics in;
  in.fx = 100.0; in.fy = 100.0;
  in.cx = (w - 1) / 2.0; in.cy = (h - 1) / 2.0;
  in.width = w; in.height = h;
  return in;
}

DepthProjectionConfig allPixels()
{
  DepthProjectionConfig cfg;
  cfg.subsample = 1;
  cfg.min_depth_m = 0.05;
  cfg.max_depth_m = 10.0;
  return cfg;
}
}  // namespace

TEST(DepthProjection, Uint16IsMillimetresFloat32IsMetres)
{
  const auto intr = makeIntrinsics();
  const auto cfg = allPixels();
  const uint32_t w = intr.width, h = intr.height;

  // Same scene, 1.234 m everywhere, expressed in both REP-118 encodings.
  std::vector<uint8_t> u16(static_cast<size_t>(w) * h * 2);
  std::vector<uint8_t> f32(static_cast<size_t>(w) * h * 4);
  const uint16_t mm = 1234;
  const float m = 1.234f;
  for (size_t i = 0; i < static_cast<size_t>(w) * h; ++i) {
    std::memcpy(u16.data() + i * 2, &mm, 2);
    std::memcpy(f32.data() + i * 4, &m, 4);
  }

  const auto a = projectDepthImage(u16.data(), u16.size(), w, h, w * 2, "16UC1", intr, cfg);
  const auto b = projectDepthImage(f32.data(), f32.size(), w, h, w * 4, "32FC1", intr, cfg);

  ASSERT_EQ(a.status, DepthStatus::kOk);
  ASSERT_EQ(b.status, DepthStatus::kOk);
  ASSERT_EQ(a.points.size(), b.points.size());
  ASSERT_EQ(a.points.size(), static_cast<size_t>(w) * h);

  // 1 mm quantisation is the only legitimate difference between the two.
  for (size_t i = 0; i < a.points.size(); ++i) {
    EXPECT_NEAR(a.points[i].x(), b.points[i].x(), 1e-4) << i;
    EXPECT_NEAR(a.points[i].y(), b.points[i].y(), 1e-4) << i;
    EXPECT_NEAR(a.points[i].z(), b.points[i].z(), 1e-4) << i;
  }
  // Catches the classic "multiplied by 0.001 twice" bug.
  EXPECT_NEAR(a.points.front().z(), 1.234, 1e-4);
}

TEST(DepthProjection, ProjectsPixelOffsetsWithIntrinsics)
{
  auto intr = makeIntrinsics(3, 3);
  intr.cx = 1.0; intr.cy = 1.0;
  const auto cfg = allPixels();

  std::vector<uint8_t> buf(3 * 3 * 4);
  const float m = 2.0f;
  for (size_t i = 0; i < 9; ++i) {
    std::memcpy(buf.data() + i * 4, &m, 4);
  }
  const auto r = projectDepthImage(buf.data(), buf.size(), 3, 3, 12, "32FC1", intr, cfg);
  ASSERT_EQ(r.status, DepthStatus::kOk);
  ASSERT_EQ(r.points.size(), 9u);

  // Pixel (0,0): x = (0-1)*2/100, y = (0-1)*2/100, z = 2
  EXPECT_NEAR(r.points[0].x(), -0.02, 1e-6);
  EXPECT_NEAR(r.points[0].y(), -0.02, 1e-6);
  EXPECT_NEAR(r.points[0].z(), 2.0, 1e-6);
  // Principal-point pixel (1,1) sits exactly on the optical axis.
  EXPECT_NEAR(r.points[4].x(), 0.0, 1e-6);
  EXPECT_NEAR(r.points[4].y(), 0.0, 1e-6);
}

TEST(DepthProjection, ZeroAndNonFiniteAreNotFloorPoints)
{
  const auto intr = makeIntrinsics(2, 1);
  const auto cfg = allPixels();

  const uint16_t u[2] = {0, 500};
  const auto a = projectDepthImage(
    reinterpret_cast<const uint8_t *>(u), sizeof(u), 2, 1, 4, "16UC1", intr, cfg);
  ASSERT_EQ(a.status, DepthStatus::kOk);
  EXPECT_EQ(a.points.size(), 1u);
  EXPECT_EQ(a.invalid_raw, 1u);

  const float f_zero[2] = {0.0f, 1.0f};
  const float f_nan[2] = {std::numeric_limits<float>::quiet_NaN(), 1.0f};
  const float f_inf[2] = {std::numeric_limits<float>::infinity(), 1.0f};
  for (const float * buf : {f_zero, f_nan, f_inf}) {
    const auto r = projectDepthImage(
      reinterpret_cast<const uint8_t *>(buf), 8, 2, 1, 8, "32FC1", intr, cfg);
    ASSERT_EQ(r.status, DepthStatus::kOk);
    EXPECT_EQ(r.points.size(), 1u);
    EXPECT_EQ(r.invalid_raw, 1u);
  }
}

TEST(DepthProjection, RangeGateRejectsOutOfRangeButKeepsThemDistinct)
{
  const auto intr = makeIntrinsics(3, 1);
  DepthProjectionConfig cfg = allPixels();
  cfg.min_depth_m = 0.5;
  cfg.max_depth_m = 2.0;

  const float f[3] = {0.1f, 1.0f, 9.0f};
  const auto r = projectDepthImage(
    reinterpret_cast<const uint8_t *>(f), sizeof(f), 3, 1, 12, "32FC1", intr, cfg);
  ASSERT_EQ(r.status, DepthStatus::kOk);
  EXPECT_EQ(r.points.size(), 1u);
  EXPECT_EQ(r.out_of_range, 2u);
  EXPECT_EQ(r.invalid_raw, 0u);
  EXPECT_NEAR(r.valid_ratio(), 1.0 / 3.0, 1e-9);
}

TEST(DepthProjection, RejectsRatherThanGuessesOnBadInputs)
{
  const auto intr = makeIntrinsics(2, 1);
  const auto cfg = allPixels();
  const float f[2] = {1.0f, 1.0f};
  const auto * buf = reinterpret_cast<const uint8_t *>(f);

  // Unsupported encoding is never reinterpreted as mm or m.
  EXPECT_EQ(
    projectDepthImage(buf, 8, 2, 1, 8, "bgr8", intr, cfg).status,
    DepthStatus::kUnsupportedEncoding);

  // Truncated payload.
  EXPECT_EQ(
    projectDepthImage(buf, 4, 2, 1, 8, "32FC1", intr, cfg).status,
    DepthStatus::kSizeMismatch);

  // Missing / unusable CameraInfo must not fall back to an invented focal length.
  Intrinsics empty;
  EXPECT_EQ(
    projectDepthImage(buf, 8, 2, 1, 8, "32FC1", empty, cfg).status,
    DepthStatus::kNoIntrinsics);

  // CameraInfo describing a different stream (e.g. RGB-aligned vs raw depth).
  auto wrong = makeIntrinsics(640, 480);
  EXPECT_EQ(
    projectDepthImage(buf, 8, 2, 1, 8, "32FC1", wrong, cfg).status,
    DepthStatus::kResolutionMismatch);

  EXPECT_EQ(
    projectDepthImage(nullptr, 8, 2, 1, 8, "32FC1", intr, cfg).status,
    DepthStatus::kSizeMismatch);
}

TEST(DepthProjection, HonoursRowStepPadding)
{
  auto intr = makeIntrinsics(2, 2);
  const auto cfg = allPixels();
  // 2 px * 4 bytes = 8, but the driver pads each row to 16 bytes.
  std::vector<uint8_t> buf(2 * 16, 0);
  const float m = 1.0f;
  for (uint32_t v = 0; v < 2; ++v) {
    for (uint32_t u = 0; u < 2; ++u) {
      std::memcpy(buf.data() + v * 16 + u * 4, &m, 4);
    }
  }
  const auto r = projectDepthImage(buf.data(), buf.size(), 2, 2, 16, "32FC1", intr, cfg);
  ASSERT_EQ(r.status, DepthStatus::kOk);
  EXPECT_EQ(r.points.size(), 4u);
}
