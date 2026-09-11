// Copyright 2026 rescue-ugv-project
// SPDX-License-Identifier: Apache-2.0
#ifndef CAPSTONE_TERRAIN__ELEVATION_MAP_HPP_
#define CAPSTONE_TERRAIN__ELEVATION_MAP_HPP_

#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

namespace capstone_terrain
{

/// Per-cell accumulator.
///
/// `mean`/`m2` are Welford running statistics of every point that fell in the
/// cell. `variance()` is therefore the SPREAD OF THE MEASUREMENTS in the cell.
/// It is NOT a calibrated probabilistic confidence and must not be reported as
/// one. A cell with a single point has zero variance and is still unreliable,
/// which is why `n` is exposed separately and `min_observations` gates
/// `observed()`.
struct Cell
{
  uint32_t n{0};
  float mean{0.0f};
  float m2{0.0f};
  float h_min{std::numeric_limits<float>::infinity()};
  float h_max{-std::numeric_limits<float>::infinity()};
  double last_time{0.0};

  float variance() const
  {
    return n < 2 ? 0.0f : m2 / static_cast<float>(n - 1);
  }

  /// Vertical extent of the points in this cell. A large value means the cell
  /// straddles a step, a vertical face, or an overhang, so `mean` is NOT a
  /// meaningful ground height there.
  float spread() const
  {
    return n == 0 ? 0.0f : (h_max - h_min);
  }

  void reset()
  {
    *this = Cell{};
  }
};

/// Rolling, gravity-aligned local elevation grid.
///
/// The grid lives in a fixed, gravity-consistent frame (an `odom`-style frame),
/// NOT in the moving `base_link` frame, so accumulated frames stay aligned.
/// `recenter()` slides the window with the robot; cells that leave the window
/// are dropped rather than wrapped.
class ElevationMap
{
public:
  struct Config
  {
    double resolution{0.05};
    double size_x{3.0};
    double size_y{2.0};
    /// Observations older than this are dropped by `expire()`. This is a
    /// SAFETY-RELEVANT tuning value and must be re-validated on real hardware.
    double ttl_sec{3.0};
    /// A cell is only `observed()` once it has at least this many points.
    uint32_t min_observations{2};
    /// A cell whose point spread exceeds this is flagged as vertically
    /// conflicted and is never averaged into flat, traversable ground.
    double vertical_conflict_m{0.04};
  };

  void configure(const Config & cfg);
  const Config & config() const {return cfg_;}

  void clear();

  /// Move the window so it is centred on (x, y). The centre is snapped to the
  /// cell lattice so that re-centring never resamples heights.
  void recenter(double x, double y);

  /// Accumulate one point. Returns false if the point is outside the window.
  bool addPoint(double x, double y, double z, double stamp_sec);

  /// Reset every cell whose last observation is older than `now_sec - ttl`.
  /// Returns the number of cells that expired.
  size_t expire(double now_sec);

  int nx() const {return nx_;}
  int ny() const {return ny_;}
  double resolution() const {return cfg_.resolution;}
  /// World coordinate of the lower-left CORNER of cell (0, 0).
  double originX() const {return origin_x_;}
  double originY() const {return origin_y_;}
  double centerX() const {return origin_x_ + 0.5 * nx_ * cfg_.resolution;}
  double centerY() const {return origin_y_ + 0.5 * ny_ * cfg_.resolution;}

  /// Centre coordinate of cell (ix, iy).
  double cellCenterX(int ix) const {return origin_x_ + (ix + 0.5) * cfg_.resolution;}
  double cellCenterY(int iy) const {return origin_y_ + (iy + 0.5) * cfg_.resolution;}

  bool inside(int ix, int iy) const
  {
    return ix >= 0 && iy >= 0 && ix < nx_ && iy < ny_;
  }

  const Cell & at(int ix, int iy) const {return cells_[index(ix, iy)];}

  /// True when the cell has enough points to be used for terrain decisions.
  bool observed(int ix, int iy) const;

  /// True when the cell's points span more than `vertical_conflict_m`.
  bool conflicted(int ix, int iy) const;

  size_t observedCount() const;

  /// Convert a world coordinate to cell indices. Returns false if outside.
  bool worldToCell(double x, double y, int * ix, int * iy) const;

private:
  size_t index(int ix, int iy) const
  {
    return static_cast<size_t>(iy) * static_cast<size_t>(nx_) + static_cast<size_t>(ix);
  }

  Config cfg_{};
  int nx_{0};
  int ny_{0};
  double origin_x_{0.0};
  double origin_y_{0.0};
  std::vector<Cell> cells_;
};

}  // namespace capstone_terrain

#endif  // CAPSTONE_TERRAIN__ELEVATION_MAP_HPP_
