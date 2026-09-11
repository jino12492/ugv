// Copyright 2026 rescue-ugv-project
// SPDX-License-Identifier: Apache-2.0
#include <cmath>
#include <functional>

#include <gtest/gtest.h>

#include "capstone_terrain/elevation_map.hpp"
#include "capstone_terrain/traversability.hpp"

using capstone_terrain::ElevationMap;
using capstone_terrain::Reason;
using capstone_terrain::TerrainAnalysis;
using capstone_terrain::TerrainStatus;
using capstone_terrain::TraversabilityConfig;
using capstone_terrain::analyse;

namespace
{
constexpr double kRes = 0.05;
constexpr int kN = 20;   // 1.0 m x 1.0 m window

ElevationMap makeMap()
{
  ElevationMap::Config c;
  c.resolution = kRes;
  c.size_x = kN * kRes;
  c.size_y = kN * kRes;
  c.ttl_sec = 100.0;
  c.min_observations = 1;
  c.vertical_conflict_m = 0.04;
  ElevationMap m;
  m.configure(c);
  m.recenter(0.0, 0.0);
  return m;
}

/// Drop `per_cell` points into every cell using a world-space height function.
/// `keep` decides which cells get any points at all, so holes can be modelled.
void fill(
  ElevationMap & m,
  const std::function<double(double, double)> & height,
  const std::function<bool(double, double)> & keep = nullptr,
  int per_cell = 4,
  double t = 1.0)
{
  for (int iy = 0; iy < m.ny(); ++iy) {
    for (int ix = 0; ix < m.nx(); ++ix) {
      const double x = m.cellCenterX(ix);
      const double y = m.cellCenterY(iy);
      if (keep && !keep(x, y)) {
        continue;
      }
      for (int k = 0; k < per_cell; ++k) {
        m.addPoint(x, y, height(x, y), t);
      }
    }
  }
}

TerrainStatus statusAt(const TerrainAnalysis & a, int ix, int iy)
{
  return a.status[static_cast<size_t>(iy) * a.nx + ix];
}
float slopeAt(const TerrainAnalysis & a, int ix, int iy)
{
  return a.slope_deg[static_cast<size_t>(iy) * a.nx + ix];
}
uint8_t reasonAt(const TerrainAnalysis & a, int ix, int iy)
{
  return a.reason[static_cast<size_t>(iy) * a.nx + ix];
}
}  // namespace

TEST(Traversability, NoiselessFlatFloorIsClearAndLevel)
{
  ElevationMap m = makeMap();
  fill(m, [](double, double) {return 0.0;});
  const auto a = analyse(m, TraversabilityConfig{}, 1.0);

  // Interior only: border cells legitimately have a truncated fit window.
  for (int iy = 3; iy < kN - 3; ++iy) {
    for (int ix = 3; ix < kN - 3; ++ix) {
      EXPECT_EQ(statusAt(a, ix, iy), TerrainStatus::kClear) << ix << "," << iy;
      EXPECT_NEAR(slopeAt(a, ix, iy), 0.0f, 1e-4f) << ix << "," << iy;
    }
  }
  EXPECT_EQ(a.count(TerrainStatus::kUnknown), 0u);
}

// A clean ramp must be reported as a slope, NOT as rough ground: residuals are
// taken about the fitted inclined plane, not about a horizontal one.
TEST(Traversability, RampReportsSlopeAndNotRoughness)
{
  const double slope_deg = 15.0;
  const double grade = std::tan(slope_deg * M_PI / 180.0);

  ElevationMap m = makeMap();
  fill(m, [grade](double x, double) {return grade * x;});
  const auto a = analyse(m, TraversabilityConfig{}, 1.0);

  for (int iy = 3; iy < kN - 3; ++iy) {
    for (int ix = 3; ix < kN - 3; ++ix) {
      EXPECT_NEAR(slopeAt(a, ix, iy), static_cast<float>(slope_deg), 0.05f);
      // 15 deg sits between caution (10) and blocked (20) in the defaults.
      EXPECT_EQ(statusAt(a, ix, iy), TerrainStatus::kCaution);
      EXPECT_TRUE(reasonAt(a, ix, iy) & Reason::kSlope);
      EXPECT_FALSE(reasonAt(a, ix, iy) & Reason::kRoughness)
        << "a clean ramp must not be classified as rough terrain";
    }
  }
}

TEST(Traversability, SteepRampIsBlocked)
{
  const double grade = std::tan(35.0 * M_PI / 180.0);
  ElevationMap m = makeMap();
  fill(m, [grade](double x, double) {return grade * x;});
  const auto a = analyse(m, TraversabilityConfig{}, 1.0);
  EXPECT_EQ(statusAt(a, kN / 2, kN / 2), TerrainStatus::kBlocked);
  EXPECT_TRUE(reasonAt(a, kN / 2, kN / 2) & Reason::kSlope);
}

// A 6 cm curb exceeds the 4 cm step limit. Plane fitting must not smooth it
// into a gentle ramp.
TEST(Traversability, CurbSurvivesAsAStepNotASmoothRamp)
{
  ElevationMap m = makeMap();
  fill(m, [](double x, double) {return x >= 0.0 ? 0.06 : 0.0;});
  const auto a = analyse(m, TraversabilityConfig{}, 1.0);

  size_t step_blocked = 0;
  for (size_t k = 0; k < a.status.size(); ++k) {
    if (a.status[k] == TerrainStatus::kBlocked && (a.reason[k] & Reason::kStep)) {
      ++step_blocked;
    }
  }
  EXPECT_GT(step_blocked, 0u) << "the curb must produce BLOCKED cells with a step reason";

  // Far from the edge the floor on both sides is still clear.
  EXPECT_EQ(statusAt(a, 2, kN / 2), TerrainStatus::kClear);
  EXPECT_EQ(statusAt(a, kN - 3, kN / 2), TerrainStatus::kClear);
}

// A drop-off that is actually MEASURED must be preserved as a hazard, and the
// lower floor must keep its negative height.
TEST(Traversability, ObservedDescendingTerrainIsPreserved)
{
  ElevationMap m = makeMap();
  fill(m, [](double x, double) {return x >= 0.0 ? -0.10 : 0.0;});
  const auto a = analyse(m, TraversabilityConfig{}, 1.0);

  const size_t low = static_cast<size_t>(kN / 2) * a.nx + (kN - 3);
  EXPECT_NEAR(a.height[low], -0.10f, 1e-5f);

  size_t step_blocked = 0;
  for (size_t k = 0; k < a.status.size(); ++k) {
    if (a.status[k] == TerrainStatus::kBlocked && (a.reason[k] & Reason::kStep)) {
      ++step_blocked;
    }
  }
  EXPECT_GT(step_blocked, 0u);
}

// The safety-critical case: a depth hole is UNKNOWN. It must be neither
// declared safe floor nor invented as a cliff.
TEST(Traversability, DepthHoleStaysUnknownAndIsNeverFilled)
{
  ElevationMap m = makeMap();
  fill(
    m, [](double, double) {return 0.0;},
    [](double x, double y) {return !(std::abs(x) < 0.15 && std::abs(y) < 0.15);});

  const auto a = analyse(m, TraversabilityConfig{}, 1.0);

  const int cx = kN / 2, cy = kN / 2;
  EXPECT_EQ(statusAt(a, cx, cy), TerrainStatus::kUnknown);
  EXPECT_TRUE(reasonAt(a, cx, cy) & Reason::kUnobserved);
  EXPECT_TRUE(std::isnan(a.height[static_cast<size_t>(cy) * a.nx + cx]))
    << "an unobserved cell must not be given an interpolated height";
  EXPECT_GT(a.count(TerrainStatus::kUnknown), 0u);
  // Surrounding floor is still usable; the hole does not poison the whole map.
  EXPECT_EQ(statusAt(a, 2, 2), TerrainStatus::kClear);
}

TEST(Traversability, EmptyMapIsEntirelyUnknownNotClear)
{
  ElevationMap m = makeMap();
  const auto a = analyse(m, TraversabilityConfig{}, 1.0);
  EXPECT_EQ(a.count(TerrainStatus::kUnknown), a.status.size());
  EXPECT_EQ(a.count(TerrainStatus::kClear), 0u);
}

// After the TTL passes with no new input, the map must not remain "safe".
TEST(Traversability, ExpiredMapReturnsToUnknown)
{
  ElevationMap::Config c;
  c.resolution = kRes; c.size_x = kN * kRes; c.size_y = kN * kRes;
  c.ttl_sec = 1.0; c.min_observations = 1; c.vertical_conflict_m = 0.04;
  ElevationMap m;
  m.configure(c);
  m.recenter(0.0, 0.0);
  fill(m, [](double, double) {return 0.0;}, nullptr, 4, 10.0);

  EXPECT_GT(analyse(m, TraversabilityConfig{}, 10.0).count(TerrainStatus::kClear), 0u);
  m.expire(20.0);
  const auto after = analyse(m, TraversabilityConfig{}, 20.0);
  EXPECT_EQ(after.count(TerrainStatus::kClear), 0u);
  EXPECT_EQ(after.count(TerrainStatus::kUnknown), after.status.size());
}

TEST(Traversability, VerticalConflictInOneCellIsNotAveragedIntoFlatGround)
{
  ElevationMap m = makeMap();
  fill(m, [](double, double) {return 0.0;});
  // Same cell also sees the top of a thin 12 cm post.
  const double x = m.cellCenterX(kN / 2);
  const double y = m.cellCenterY(kN / 2);
  for (int k = 0; k < 4; ++k) {
    m.addPoint(x, y, 0.12, 1.0);
  }

  const auto a = analyse(m, TraversabilityConfig{}, 1.0);
  EXPECT_EQ(statusAt(a, kN / 2, kN / 2), TerrainStatus::kBlocked);
  EXPECT_TRUE(reasonAt(a, kN / 2, kN / 2) & Reason::kVerticalConflict);
}

TEST(Traversability, InflationNeverPromotesUnknownToKnown)
{
  ElevationMap m = makeMap();
  fill(
    m, [](double x, double) {return x >= 0.0 ? 0.06 : 0.0;},
    [](double x, double y) {return !(std::abs(x - 0.30) < 0.10 && std::abs(y) < 0.10);});

  TraversabilityConfig cfg;
  cfg.inflation_radius_m = 0.15;
  const auto a = analyse(m, cfg, 1.0);

  int ix = 0, iy = 0;
  ASSERT_TRUE(m.worldToCell(0.30, 0.0, &ix, &iy));
  EXPECT_EQ(statusAt(a, ix, iy), TerrainStatus::kUnknown)
    << "inflation must not overwrite an unobserved cell";

  const auto no_inflation = analyse(m, TraversabilityConfig{}, 1.0);
  EXPECT_GT(
    a.count(TerrainStatus::kBlocked),
    no_inflation.count(TerrainStatus::kBlocked)) << "inflation must widen BLOCKED";
}

TEST(Traversability, DefaultConfigDeclaresFootprintUnvalidated)
{
  const TraversabilityConfig cfg;
  EXPECT_FALSE(cfg.footprint_validated);
  EXPECT_DOUBLE_EQ(cfg.inflation_radius_m, 0.0);
}
