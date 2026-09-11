// Copyright 2026 rescue-ugv-project
// SPDX-License-Identifier: Apache-2.0
#include "capstone_terrain/traversability.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include <Eigen/Dense>

namespace capstone_terrain
{

namespace
{
constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
constexpr double kRad2Deg = 180.0 / M_PI;
}  // namespace

size_t TerrainAnalysis::count(TerrainStatus s) const
{
  return static_cast<size_t>(std::count(status.begin(), status.end(), s));
}

TerrainAnalysis analyse(
  const ElevationMap & map,
  const TraversabilityConfig & cfg,
  double now_sec)
{
  TerrainAnalysis out;
  out.nx = map.nx();
  out.ny = map.ny();
  const size_t n = static_cast<size_t>(out.nx) * static_cast<size_t>(out.ny);

  out.status.assign(n, TerrainStatus::kUnknown);
  out.height.assign(n, kNaN);
  out.slope_deg.assign(n, kNaN);
  out.roughness_m.assign(n, kNaN);
  out.step_m.assign(n, kNaN);
  out.age_sec.assign(n, kNaN);
  out.n_obs.assign(n, 0u);
  out.reason.assign(n, Reason::kNone);

  const double res = map.resolution();
  const int r = std::max(1, cfg.fit_radius_cells);

  for (int iy = 0; iy < out.ny; ++iy) {
    for (int ix = 0; ix < out.nx; ++ix) {
      const size_t k = static_cast<size_t>(iy) * out.nx + ix;
      const Cell & c = map.at(ix, iy);
      out.n_obs[k] = c.n;

      if (!map.observed(ix, iy)) {
        // Never observed, too few points, or already expired. This stays
        // UNKNOWN: it is neither a confirmed hole nor confirmed flat ground.
        out.reason[k] |= Reason::kUnobserved;
        continue;
      }

      out.height[k] = c.mean;
      out.age_sec[k] = static_cast<float>(now_sec - c.last_time);

      // ---- local plane fit: z = a*dx + b*dy + c ----
      Eigen::Matrix3d ata = Eigen::Matrix3d::Zero();
      Eigen::Vector3d atb = Eigen::Vector3d::Zero();
      int used = 0;
      for (int dy = -r; dy <= r; ++dy) {
        for (int dx = -r; dx <= r; ++dx) {
          const int jx = ix + dx;
          const int jy = iy + dy;
          if (!map.observed(jx, jy)) {
            continue;
          }
          const Eigen::Vector3d row(dx * res, dy * res, 1.0);
          const double z = map.at(jx, jy).mean;
          ata += row * row.transpose();
          atb += row * z;
          ++used;
        }
      }

      bool have_fit = false;
      double a = 0.0;
      double b = 0.0;
      double c0 = 0.0;
      if (used >= cfg.min_fit_cells) {
        const Eigen::LDLT<Eigen::Matrix3d> ldlt(ata);
        if (ldlt.info() == Eigen::Success && ata.determinant() > 1e-12) {
          const Eigen::Vector3d sol = ldlt.solve(atb);
          if (sol.allFinite()) {
            a = sol(0);
            b = sol(1);
            c0 = sol(2);
            have_fit = true;
          }
        }
      }

      if (!have_fit) {
        // Not enough observed neighbours to say anything about slope. Report
        // UNKNOWN rather than assuming the cell is flat.
        out.reason[k] |= Reason::kInsufficientNeighbours;
        continue;
      }

      const double slope_deg = std::atan(std::sqrt(a * a + b * b)) * kRad2Deg;
      out.slope_deg[k] = static_cast<float>(slope_deg);

      // ---- roughness: RMS residual about the FITTED PLANE ----
      // Residuals are taken against the inclined plane, so a clean ramp has a
      // near-zero roughness instead of being mislabelled as rough ground.
      double sum_sq = 0.0;
      int res_n = 0;
      for (int dy = -r; dy <= r; ++dy) {
        for (int dx = -r; dx <= r; ++dx) {
          const int jx = ix + dx;
          const int jy = iy + dy;
          if (!map.observed(jx, jy)) {
            continue;
          }
          const double pred = a * (dx * res) + b * (dy * res) + c0;
          const double d = map.at(jx, jy).mean - pred;
          sum_sq += d * d;
          ++res_n;
        }
      }
      const double roughness = res_n > 0 ? std::sqrt(sum_sq / res_n) : 0.0;
      out.roughness_m[k] = static_cast<float>(roughness);

      // ---- step: largest height discontinuity to a 4/8-neighbour ----
      // Computed directly from neighbouring cell heights, NOT from the plane
      // fit, so a curb is not smoothed away into a gentle slope.
      double step = 0.0;
      bool have_step = false;
      for (int dy = -1; dy <= 1; ++dy) {
        for (int dx = -1; dx <= 1; ++dx) {
          if (dx == 0 && dy == 0) {
            continue;
          }
          const int jx = ix + dx;
          const int jy = iy + dy;
          if (!map.observed(jx, jy)) {
            continue;
          }
          step = std::max(step, std::abs(
              static_cast<double>(map.at(jx, jy).mean) - static_cast<double>(c.mean)));
          have_step = true;
        }
      }
      if (have_step) {
        out.step_m[k] = static_cast<float>(step);
      }

      // ---- fuse ----
      uint8_t reason = Reason::kNone;
      TerrainStatus st = TerrainStatus::kClear;
      auto raise = [&st](TerrainStatus s) {
          if (static_cast<int>(s) > static_cast<int>(st)) {st = s;}
        };

      if (slope_deg > cfg.max_slope_deg) {
        raise(TerrainStatus::kBlocked); reason |= Reason::kSlope;
      } else if (slope_deg > cfg.caution_slope_deg) {
        raise(TerrainStatus::kCaution); reason |= Reason::kSlope;
      }

      if (roughness > cfg.max_roughness_m) {
        raise(TerrainStatus::kBlocked); reason |= Reason::kRoughness;
      } else if (roughness > cfg.caution_roughness_m) {
        raise(TerrainStatus::kCaution); reason |= Reason::kRoughness;
      }

      if (have_step) {
        if (step > cfg.max_step_m) {
          raise(TerrainStatus::kBlocked); reason |= Reason::kStep;
        } else if (step > cfg.caution_step_m) {
          raise(TerrainStatus::kCaution); reason |= Reason::kStep;
        }
      }

      // A cell whose own points span a vertical face is never averaged into
      // safe ground: its `mean` does not describe a single surface.
      if (map.conflicted(ix, iy)) {
        const double spread = c.spread();
        raise(spread > cfg.max_step_m ? TerrainStatus::kBlocked : TerrainStatus::kCaution);
        reason |= Reason::kVerticalConflict;
      }

      out.reason[k] = reason;
      out.status[k] = st;
    }
  }

  // ---- optional footprint inflation ----
  if (cfg.inflation_radius_m > 0.0) {
    const int ir = static_cast<int>(std::ceil(cfg.inflation_radius_m / res));
    std::vector<TerrainStatus> inflated = out.status;
    for (int iy = 0; iy < out.ny; ++iy) {
      for (int ix = 0; ix < out.nx; ++ix) {
        if (out.status[static_cast<size_t>(iy) * out.nx + ix] != TerrainStatus::kBlocked) {
          continue;
        }
        for (int dy = -ir; dy <= ir; ++dy) {
          for (int dx = -ir; dx <= ir; ++dx) {
            if (std::hypot(dx * res, dy * res) > cfg.inflation_radius_m) {
              continue;
            }
            const int jx = ix + dx;
            const int jy = iy + dy;
            if (!map.inside(jx, jy)) {
              continue;
            }
            const size_t j = static_cast<size_t>(jy) * out.nx + jx;
            // Inflation never overwrites UNKNOWN: an unobserved cell must not
            // be promoted to a "known" state by a neighbour.
            if (inflated[j] == TerrainStatus::kClear ||
              inflated[j] == TerrainStatus::kCaution)
            {
              inflated[j] = TerrainStatus::kBlocked;
              out.reason[j] |= Reason::kInflated;
            }
          }
        }
      }
    }
    out.status.swap(inflated);
  }

  return out;
}

}  // namespace capstone_terrain
