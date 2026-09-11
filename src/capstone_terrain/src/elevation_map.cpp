// Copyright 2026 rescue-ugv-project
// SPDX-License-Identifier: Apache-2.0
#include "capstone_terrain/elevation_map.hpp"

#include <algorithm>
#include <cmath>

namespace capstone_terrain
{

void ElevationMap::configure(const Config & cfg)
{
  cfg_ = cfg;
  if (cfg_.resolution <= 0.0) {
    cfg_.resolution = 0.05;
  }
  nx_ = std::max(1, static_cast<int>(std::lround(cfg_.size_x / cfg_.resolution)));
  ny_ = std::max(1, static_cast<int>(std::lround(cfg_.size_y / cfg_.resolution)));
  cells_.assign(static_cast<size_t>(nx_) * static_cast<size_t>(ny_), Cell{});
  // Keep whatever centre we already had; default is the origin.
  recenter(centerX(), centerY());
}

void ElevationMap::clear()
{
  std::fill(cells_.begin(), cells_.end(), Cell{});
}

void ElevationMap::recenter(double x, double y)
{
  if (cells_.empty()) {
    return;
  }
  const double res = cfg_.resolution;
  // Snap the lower-left corner to the global cell lattice so that sliding the
  // window is a pure integer shift: heights are never resampled or blurred.
  const long new_ox_cells = std::lround((x - 0.5 * nx_ * res) / res);
  const long new_oy_cells = std::lround((y - 0.5 * ny_ * res) / res);
  const long old_ox_cells = std::lround(origin_x_ / res);
  const long old_oy_cells = std::lround(origin_y_ / res);

  const long dx = new_ox_cells - old_ox_cells;
  const long dy = new_oy_cells - old_oy_cells;

  if (dx == 0 && dy == 0) {
    origin_x_ = static_cast<double>(new_ox_cells) * res;
    origin_y_ = static_cast<double>(new_oy_cells) * res;
    return;
  }

  if (std::abs(dx) >= nx_ || std::abs(dy) >= ny_) {
    clear();
  } else {
    std::vector<Cell> shifted(cells_.size(), Cell{});
    for (int iy = 0; iy < ny_; ++iy) {
      const long src_iy = iy + dy;
      if (src_iy < 0 || src_iy >= ny_) {
        continue;
      }
      for (int ix = 0; ix < nx_; ++ix) {
        const long src_ix = ix + dx;
        if (src_ix < 0 || src_ix >= nx_) {
          continue;
        }
        shifted[index(ix, iy)] =
          cells_[index(static_cast<int>(src_ix), static_cast<int>(src_iy))];
      }
    }
    cells_.swap(shifted);
  }

  origin_x_ = static_cast<double>(new_ox_cells) * res;
  origin_y_ = static_cast<double>(new_oy_cells) * res;
}

bool ElevationMap::worldToCell(double x, double y, int * ix, int * iy) const
{
  const int cx = static_cast<int>(std::floor((x - origin_x_) / cfg_.resolution));
  const int cy = static_cast<int>(std::floor((y - origin_y_) / cfg_.resolution));
  if (!inside(cx, cy)) {
    return false;
  }
  *ix = cx;
  *iy = cy;
  return true;
}

bool ElevationMap::addPoint(double x, double y, double z, double stamp_sec)
{
  int ix = 0;
  int iy = 0;
  if (!worldToCell(x, y, &ix, &iy)) {
    return false;
  }
  Cell & c = cells_[index(ix, iy)];

  // Welford online mean/variance.
  ++c.n;
  const float zf = static_cast<float>(z);
  const float delta = zf - c.mean;
  c.mean += delta / static_cast<float>(c.n);
  c.m2 += delta * (zf - c.mean);

  c.h_min = std::min(c.h_min, zf);
  c.h_max = std::max(c.h_max, zf);
  c.last_time = std::max(c.last_time, stamp_sec);
  return true;
}

size_t ElevationMap::expire(double now_sec)
{
  if (cfg_.ttl_sec <= 0.0) {
    return 0;
  }
  const double cutoff = now_sec - cfg_.ttl_sec;
  size_t expired = 0;
  for (Cell & c : cells_) {
    if (c.n > 0 && c.last_time < cutoff) {
      c.reset();
      ++expired;
    }
  }
  return expired;
}

bool ElevationMap::observed(int ix, int iy) const
{
  if (!inside(ix, iy)) {
    return false;
  }
  return cells_[index(ix, iy)].n >= std::max(1u, cfg_.min_observations);
}

bool ElevationMap::conflicted(int ix, int iy) const
{
  if (!inside(ix, iy)) {
    return false;
  }
  const Cell & c = cells_[index(ix, iy)];
  return c.n > 0 && c.spread() > static_cast<float>(cfg_.vertical_conflict_m);
}

size_t ElevationMap::observedCount() const
{
  const uint32_t need = std::max(1u, cfg_.min_observations);
  size_t count = 0;
  for (const Cell & c : cells_) {
    if (c.n >= need) {
      ++count;
    }
  }
  return count;
}

}  // namespace capstone_terrain
