// Copyright 2026 rescue-ugv-project
// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>

#include "capstone_terrain/elevation_map.hpp"

using capstone_terrain::ElevationMap;

namespace
{
ElevationMap::Config cfg1cm()
{
  ElevationMap::Config c;
  c.resolution = 0.10;
  c.size_x = 1.0;
  c.size_y = 1.0;
  c.ttl_sec = 2.0;
  c.min_observations = 1;
  c.vertical_conflict_m = 0.04;
  return c;
}
}  // namespace

TEST(ElevationMap, GridGeometryAndBounds)
{
  ElevationMap m;
  m.configure(cfg1cm());
  m.recenter(0.0, 0.0);

  EXPECT_EQ(m.nx(), 10);
  EXPECT_EQ(m.ny(), 10);
  EXPECT_NEAR(m.originX(), -0.5, 1e-12);
  EXPECT_NEAR(m.originY(), -0.5, 1e-12);
  EXPECT_NEAR(m.cellCenterX(0), -0.45, 1e-12);

  int ix = -1, iy = -1;
  EXPECT_TRUE(m.worldToCell(0.0, 0.0, &ix, &iy));
  EXPECT_EQ(ix, 5);
  EXPECT_EQ(iy, 5);
  EXPECT_FALSE(m.worldToCell(10.0, 0.0, &ix, &iy));
  EXPECT_FALSE(m.addPoint(10.0, 0.0, 0.0, 1.0));
}

TEST(ElevationMap, MeanSpreadAndObservationGating)
{
  auto c = cfg1cm();
  c.min_observations = 3;
  ElevationMap m;
  m.configure(c);
  m.recenter(0.0, 0.0);

  ASSERT_TRUE(m.addPoint(0.0, 0.0, 1.0, 1.0));
  EXPECT_FALSE(m.observed(5, 5)) << "one point must not count as an observed cell";
  ASSERT_TRUE(m.addPoint(0.0, 0.0, 2.0, 1.0));
  ASSERT_TRUE(m.addPoint(0.0, 0.0, 3.0, 1.0));
  EXPECT_TRUE(m.observed(5, 5));

  const auto & cell = m.at(5, 5);
  EXPECT_EQ(cell.n, 3u);
  EXPECT_NEAR(cell.mean, 2.0f, 1e-6);
  EXPECT_NEAR(cell.variance(), 1.0f, 1e-6);
  EXPECT_NEAR(cell.h_min, 1.0f, 1e-6);
  EXPECT_NEAR(cell.h_max, 3.0f, 1e-6);
  EXPECT_NEAR(cell.spread(), 2.0f, 1e-6);
}

// A cell that sees both the floor and the top of a step must be flagged rather
// than quietly averaged into a smooth, traversable-looking height.
TEST(ElevationMap, VerticalConflictIsFlagged)
{
  ElevationMap m;
  m.configure(cfg1cm());
  m.recenter(0.0, 0.0);

  m.addPoint(0.0, 0.0, 0.00, 1.0);
  m.addPoint(0.0, 0.0, 0.01, 1.0);
  EXPECT_FALSE(m.conflicted(5, 5));

  m.addPoint(0.0, 0.0, 0.12, 1.0);   // top of a 12 cm step in the same cell
  EXPECT_TRUE(m.conflicted(5, 5));
}

TEST(ElevationMap, ExpireDropsStaleCellsOnly)
{
  ElevationMap m;
  m.configure(cfg1cm());   // ttl 2.0 s
  m.recenter(0.0, 0.0);

  m.addPoint(-0.2, 0.0, 0.5, 10.0);
  m.addPoint(0.2, 0.0, 0.5, 13.0);
  EXPECT_EQ(m.observedCount(), 2u);

  EXPECT_EQ(m.expire(14.0), 1u);       // the t=10 cell is older than the TTL
  EXPECT_EQ(m.observedCount(), 1u);

  EXPECT_EQ(m.expire(100.0), 1u);      // a dead input stream ages the map out
  EXPECT_EQ(m.observedCount(), 0u);
}

// Sliding the window must be a pure integer shift: heights keep their world
// position and are never resampled.
TEST(ElevationMap, RecenterShiftsWithoutResampling)
{
  ElevationMap m;
  m.configure(cfg1cm());
  m.recenter(0.0, 0.0);

  m.addPoint(0.25, 0.05, 1.5, 1.0);
  int ix = 0, iy = 0;
  ASSERT_TRUE(m.worldToCell(0.25, 0.05, &ix, &iy));
  ASSERT_TRUE(m.observed(ix, iy));

  m.recenter(0.30, 0.00);
  int jx = 0, jy = 0;
  ASSERT_TRUE(m.worldToCell(0.25, 0.05, &jx, &jy));
  EXPECT_TRUE(m.observed(jx, jy)) << "the observation must survive the shift";
  EXPECT_NEAR(m.at(jx, jy).mean, 1.5f, 1e-6);
  EXPECT_NEAR(m.cellCenterX(jx), 0.25, 1e-9);

  // Shifting far away drops everything instead of wrapping it around.
  m.recenter(100.0, 100.0);
  EXPECT_EQ(m.observedCount(), 0u);
}

TEST(ElevationMap, NegativeHeightsAreKept)
{
  ElevationMap m;
  m.configure(cfg1cm());
  m.recenter(0.0, 0.0);
  ASSERT_TRUE(m.addPoint(0.0, 0.0, -0.08, 1.0));
  EXPECT_TRUE(m.observed(5, 5));
  EXPECT_NEAR(m.at(5, 5).mean, -0.08f, 1e-6) << "descending terrain must not be discarded";
}
