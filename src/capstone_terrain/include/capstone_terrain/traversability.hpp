// Copyright 2026 rescue-ugv-project
// SPDX-License-Identifier: Apache-2.0
#ifndef CAPSTONE_TERRAIN__TRAVERSABILITY_HPP_
#define CAPSTONE_TERRAIN__TRAVERSABILITY_HPP_

#include <cstddef>
#include <cstdint>
#include <vector>

#include "capstone_terrain/elevation_map.hpp"

namespace capstone_terrain
{

/// Geometric status of one cell.
///
/// This is a GEOMETRIC classification only. `kClear` means "passed the
/// configured geometric checks"; it says nothing about friction, soft ground,
/// glass, water or anything else that is not visible in a height map.
enum class TerrainStatus : int8_t
{
  kUnknown = -1,   ///< not observed / too few points / expired / no valid fit
  kClear = 0,
  kCaution = 1,
  kBlocked = 2,
};

/// OccupancyGrid encoding for `/terrain/traversability`. These are OUR values,
/// documented in docs/interfaces.md. They are not Nav2 costs and not a learned
/// collision probability.
inline int8_t toOccupancy(TerrainStatus s)
{
  switch (s) {
    case TerrainStatus::kClear: return 0;
    case TerrainStatus::kCaution: return 50;
    case TerrainStatus::kBlocked: return 100;
    case TerrainStatus::kUnknown: return -1;
  }
  return -1;
}

/// Reason bits, so a BLOCKED/UNKNOWN cell can be explained rather than guessed.
struct Reason
{
  static constexpr uint8_t kNone = 0;
  static constexpr uint8_t kSlope = 1 << 0;
  static constexpr uint8_t kRoughness = 1 << 1;
  static constexpr uint8_t kStep = 1 << 2;
  static constexpr uint8_t kVerticalConflict = 1 << 3;
  static constexpr uint8_t kUnobserved = 1 << 4;
  static constexpr uint8_t kInsufficientNeighbours = 1 << 5;
  static constexpr uint8_t kInflated = 1 << 6;
};

struct TraversabilityConfig
{
  /// Half-width, in cells, of the neighbourhood used for the local plane fit.
  int fit_radius_cells{2};
  /// Minimum number of observed cells in the neighbourhood before a plane fit
  /// is trusted. Below this the cell stays UNKNOWN instead of guessing.
  int min_fit_cells{6};

  // --- SYNTHETIC-TEST DEFAULTS. These are NOT measured LIMO Pro limits. ---
  double caution_slope_deg{10.0};
  double max_slope_deg{20.0};
  double caution_roughness_m{0.010};
  double max_roughness_m{0.025};
  double caution_step_m{0.020};
  double max_step_m{0.040};

  /// Radius by which BLOCKED cells are inflated, in metres. Defaults to 0.0
  /// because the LIMO Pro footprint and safety margin are NOT confirmed;
  /// with 0.0 the output is explicitly a per-cell result, not a
  /// footprint-aware traversability decision.
  double inflation_radius_m{0.0};
  bool footprint_validated{false};
};

struct TerrainAnalysis
{
  int nx{0};
  int ny{0};
  std::vector<TerrainStatus> status;
  std::vector<float> height;        ///< NaN where unobserved
  std::vector<float> slope_deg;     ///< NaN where no valid fit
  std::vector<float> roughness_m;   ///< NaN where no valid fit
  std::vector<float> step_m;        ///< NaN where no observed neighbour
  std::vector<float> age_sec;       ///< NaN where unobserved
  std::vector<uint32_t> n_obs;
  std::vector<uint8_t> reason;

  size_t count(TerrainStatus s) const;
};

/// Classify every cell of `map`. `now_sec` is used only to fill `age_sec`;
/// expiry itself is done by ElevationMap::expire().
TerrainAnalysis analyse(
  const ElevationMap & map,
  const TraversabilityConfig & cfg,
  double now_sec);

}  // namespace capstone_terrain

#endif  // CAPSTONE_TERRAIN__TRAVERSABILITY_HPP_
