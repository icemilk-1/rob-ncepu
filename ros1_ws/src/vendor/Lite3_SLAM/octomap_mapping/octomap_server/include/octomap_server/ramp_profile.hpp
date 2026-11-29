#pragma once
// Traversable ramp and landing surface recognition up to `max_ramp_slope`.
// Pure C++11, no ROS or PCL dependencies.
//
// Coordinates are in the gravity-aligned `level` frame (map orientation, Z up,
// XY origin at base_link). A ramp up to `max_ramp_slope` (default 0.50, ~26.6 deg)
// departs linearly from the primary fitted floor/ramp plane, including when the
// ramp toe lies inside the RS-Lidar-16 near-field blind spot (< ~2.1 m) or when
// the ramp levels out onto an upper/lower landing. Steps, low platforms, and
// walls fail colinearity or exceed `max_ramp_slope` and remain obstacles.
#include "octomap_server/ground_band.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <map>
#include <set>
#include <stdexcept>
#include <utility>
#include <vector>

namespace lite2_ramp {

using Cell = std::pair<int, int>;

// Linear departure profile along a radial sector:
//   height_above(primary_plane, point) ~= slope * range + intercept
struct Line {
  double slope = 0.0;
  double intercept = 0.0;
  Line() = default;
  Line(double slope_value, double intercept_value)
      : slope(slope_value), intercept(intercept_value) {}
};

struct Settings {
  double max_ramp_slope = 0.50;                // max |dz/dr| in gravity-aligned frame
  double min_ramp_slope = 0.025;               // min |d(departure)/dr| vs primary plane
  double min_ramp_span_m = 0.55;               // min radial extent of ramp segment
  double max_bin_gap_voxelized_m = 1.85;       // 16-beam far ring spacing on voxelized cloud
  double max_bin_gap_dense_m = 0.75;           // dense local ring spacing (< 4 m)
  double line_fit_tolerance_m = 0.045;         // max residual of intermediate bins
  double foot_tolerance_m = 0.08;              // max |departure| for observed floor anchor
  double blind_spot_max_first_range_m = 2.35;  // RS-Lidar-16 -15 deg blind spot limit
  double blind_spot_max_toe_range_m = 2.15;    // max implied toe range in blind spot
  double min_toe_range_m = -0.45;              // allow robot straddling the ramp toe
  double max_landing_gap_m = 2.20;             // max ring gap onto flat landing past crest
  bool voxelized = true;                       // true for 0.15 m prefiltered mapper cloud
};

inline void validate(const Settings& settings) {
  if (!std::isfinite(settings.max_ramp_slope) || settings.max_ramp_slope < 0.0 ||
      settings.max_ramp_slope > 1.5) {
    throw std::invalid_argument("max_ramp_slope must be in [0, 1.5]");
  }
  if (!std::isfinite(settings.min_ramp_slope) || settings.min_ramp_slope <= 0.0) {
    throw std::invalid_argument("min_ramp_slope must be positive");
  }
  if (!std::isfinite(settings.min_ramp_span_m) || settings.min_ramp_span_m <= 0.0) {
    throw std::invalid_argument("min_ramp_span_m must be positive");
  }
  if (!std::isfinite(settings.line_fit_tolerance_m) || settings.line_fit_tolerance_m <= 0.0) {
    throw std::invalid_argument("line_fit_tolerance_m must be positive");
  }
}

inline Cell radial_cell(double x, double y, double range, bool voxelized) {
  const double angular_scale = voxelized ? 6.0 : 10.0;
  const double radial_step = voxelized ? 0.25 : 0.18;
  return {static_cast<int>(std::floor(std::atan2(y, x) * angular_scale)),
          static_cast<int>(std::floor(range / radial_step))};
}

inline Cell grid_cell(double x, double y, double cell_size = 0.30) {
  return {static_cast<int>(std::floor(x / cell_size)),
          static_cast<int>(std::floor(y / cell_size))};
}

inline std::map<Cell, Line> fit_radial_ramps(
    const std::vector<lite2_ground::Point>& level_points,
    const lite2_ground::Plane& primary_plane,
    const Settings& settings,
    double max_range_m = 12.0,
    double max_departure_m = 1.50) {
  validate(settings);
  std::map<Cell, Line> lines;
  if (settings.max_ramp_slope < settings.min_ramp_slope) return lines;

  struct RawSample {
    double dep;
    double r;
    double z;
    bool operator<(const RawSample& other) const { return dep < other.dep; }
  };
  using SectorBins = std::map<int, std::vector<RawSample>>;
  std::map<int, SectorBins> profiles;

  for (const auto& pt : level_points) {
    if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) continue;
    const double r = std::hypot(pt.x, pt.y);
    if (r < 0.40 || r > max_range_m) continue;
    const double dep = lite2_ground::height_above(primary_plane, pt);
    if (dep < -max_departure_m || dep > max_departure_m) continue;
    const Cell bin = radial_cell(pt.x, pt.y, r, settings.voxelized);
    profiles[bin.first][bin.second].push_back(RawSample{dep, r, pt.z});
  }

  struct BinSample {
    int bin;
    double r;
    double dep;
    double z;
  };

  const double max_gap =
      settings.voxelized ? settings.max_bin_gap_voxelized_m : settings.max_bin_gap_dense_m;

  for (auto& sector_entry : profiles) {
    const int sector = sector_entry.first;
    std::vector<BinSample> samples;
    samples.reserve(sector_entry.second.size());
    for (auto& bin_entry : sector_entry.second) {
      auto& pts = bin_entry.second;
      if (!settings.voxelized && pts.size() < 3) continue;
      auto low = pts.begin() + pts.size() / 5;
      std::nth_element(pts.begin(), low, pts.end());
      samples.push_back(BinSample{bin_entry.first, low->r, low->dep, low->z});
    }

    for (std::size_t start = 0; start < samples.size(); ++start) {
      const BinSample& foot = samples[start];
      const bool observed_floor_anchor = std::abs(foot.dep) <= settings.foot_tolerance_m;
      const bool blind_spot_anchor = !observed_floor_anchor && start == 0 &&
                                     foot.r <= settings.blind_spot_max_first_range_m;
      if (!observed_floor_anchor && !blind_spot_anchor) continue;

      const std::size_t min_intervals = observed_floor_anchor ? 2u : 3u;
      for (std::size_t end = start + 1; end < samples.size(); ++end) {
        const BinSample& cur = samples[end];
        const BinSample& prev = samples[end - 1];
        const double dr = cur.r - prev.r;
        const double step_limit = 0.04 + (settings.max_ramp_slope + 0.05) * dr;
        if (dr <= 0.02 || dr > max_gap ||
            std::abs(cur.dep - prev.dep) > step_limit ||
            std::abs(cur.z - prev.z) > step_limit) {
          break;
        }
        if (end - start < min_intervals || cur.r - foot.r < settings.min_ramp_span_m) {
          continue;
        }

        const double span = cur.r - foot.r;
        const double total_dep_change = cur.dep - foot.dep;
        const double rel_slope = total_dep_change / span;
        const double world_slope = (cur.z - foot.z) / span;
        if (std::abs(rel_slope) < settings.min_ramp_slope) continue;
        if (std::abs(world_slope) > settings.max_ramp_slope + 0.02) continue;

        const double rel_intercept = foot.dep - rel_slope * foot.r;
        if (blind_spot_anchor) {
          const double r_toe = -rel_intercept / rel_slope;
          const double max_toe = std::min(settings.blind_spot_max_toe_range_m, foot.r);
          if (r_toe < settings.min_toe_range_m || r_toe > max_toe) continue;
        }

        bool fits = true;
        bool has_mid_height = false;
        for (std::size_t j = start + 1; j < end; ++j) {
          const double expected = rel_intercept + rel_slope * samples[j].r;
          if (std::abs(samples[j].dep - expected) > settings.line_fit_tolerance_m) {
            fits = false;
            break;
          }
          if (std::abs(total_dep_change) > 1e-6) {
            const double rise_fraction = (samples[j].dep - foot.dep) / total_dep_change;
            if (rise_fraction > 0.18 && rise_fraction < 0.82) {
              has_mid_height = true;
            }
          }
        }
        // Guard against a step followed by a flat plateau: require interior
        // height progression and non-flat continuation in the upper half.
        const std::size_t mid = start + (end - start) / 2;
        if (fits && cur.r - samples[mid].r > 0.15) {
          const double upper_slope = (cur.dep - samples[mid].dep) / (cur.r - samples[mid].r);
          if (upper_slope * rel_slope <= 0.0 ||
              std::abs(upper_slope) < 0.4 * std::abs(rel_slope)) {
            fits = false;
          }
        }
        if (!fits || !has_mid_height) continue;

        for (int b = foot.bin; b <= cur.bin; ++b) {
          lines[{sector, b}] = Line{rel_slope, rel_intercept};
        }

        // Propagate onto a flat upper/lower landing immediately beyond the ramp.
        if (std::abs(total_dep_change) >= 0.085) {
          const double primary_radial_slope = world_slope - rel_slope;
          const double landing_rel_slope = -primary_radial_slope;
          double prev_r = cur.r;
          double prev_z = cur.z;
          for (std::size_t k = end + 1; k < samples.size(); ++k) {
            const double gap = samples[k].r - prev_r;
            if (gap <= 0.0 || gap > settings.max_landing_gap_m) break;
            if (std::abs(samples[k].z - prev_z) > 0.06 + 0.08 * gap) break;
            const double landing_intercept = samples[k].dep - landing_rel_slope * samples[k].r;
            lines[{sector, samples[k].bin}] = Line{landing_rel_slope, landing_intercept};
            prev_r = samples[k].r;
            prev_z = samples[k].z;
          }
        }
      }
    }
  }
  return lines;
}

inline bool lookup_radial_line(const std::map<Cell, Line>& lines,
                               const Cell& bin,
                               bool voxelized,
                               Line& out) {
  const auto direct = lines.find(bin);
  if (direct != lines.end()) {
    out = direct->second;
    return true;
  }
  if (!voxelized) return false;
  const auto left = lines.find({bin.first - 1, bin.second});
  const auto right = lines.find({bin.first + 1, bin.second});
  if (left != lines.end() && right != lines.end()) {
    out = Line{0.5 * (left->second.slope + right->second.slope),
               0.5 * (left->second.intercept + right->second.intercept)};
    return true;
  }
  return false;
}

inline lite2_ground::Kind classify_on_line(
    const lite2_ground::Point& level_point,
    const lite2_ground::Plane& primary_plane,
    const Line& line,
    const lite2_ground::Settings& band) {
  const double r = std::hypot(level_point.x, level_point.y);
  const double dep = lite2_ground::height_above(primary_plane, level_point);
  const double height = dep - (line.slope * r + line.intercept);
  if (height <= lite2_ground::tolerance_at(band, r)) {
    return height >= -lite2_ground::below_tolerance_at(band, r)
               ? lite2_ground::Kind::Ground
               : lite2_ground::Kind::Ignore;
  }
  if (height <= band.max_obstacle_height_m) return lite2_ground::Kind::Obstacle;
  return lite2_ground::Kind::Ignore;
}

// Validate a 3-D RANSAC secondary plane and extract connected ramp/landing cells
// that join the primary surface (directly or via the near-field blind-spot toe).
inline std::set<Cell> filter_ramp_cells(
    const std::map<Cell, lite2_ground::Point>& inlier_cells,
    const std::set<Cell>& flat_cells,
    const lite2_ground::Plane& primary_plane,
    const lite2_ground::Plane& candidate_plane,
    const Settings& settings) {
  validate(settings);
  std::set<Cell> accepted;
  if (settings.max_ramp_slope < settings.min_ramp_slope || inlier_cells.empty()) {
    return accepted;
  }
  const double world_slope = std::hypot(candidate_plane.a, candidate_plane.b);
  if (!std::isfinite(world_slope) || world_slope > settings.max_ramp_slope + 0.02) {
    return accepted;
  }
  const double da = candidate_plane.a - primary_plane.a;
  const double db = candidate_plane.b - primary_plane.b;
  const double dc = candidate_plane.c - primary_plane.c;
  const double rel_slope = std::hypot(da, db);
  if (!std::isfinite(rel_slope) || rel_slope < 0.045) {
    return accepted;
  }

  const double touch_height_limit = 0.06 + 0.35 * settings.max_ramp_slope;
  const std::size_t min_cells = settings.voxelized ? 5u : 6u;
  std::map<Cell, lite2_ground::Point> remaining = inlier_cells;

  while (!remaining.empty()) {
    std::vector<Cell> component{remaining.begin()->first};
    std::vector<lite2_ground::Point> comp_points{remaining.begin()->second};
    remaining.erase(remaining.begin());

    double inner_r = 1e9;
    double outer_r = 0.0;
    double max_dep = 0.0;
    lite2_ground::Point inner_pt{0.0, 0.0, 0.0};
    bool touches_floor = false;

    for (std::size_t i = 0; i < component.size(); ++i) {
      const Cell cell = component[i];
      const lite2_ground::Point pt = comp_points[i];
      const double r = std::hypot(pt.x, pt.y);
      if (r < inner_r) {
        inner_r = r;
        inner_pt = pt;
      }
      outer_r = std::max(outer_r, r);
      const double dep = std::abs(lite2_ground::height_above(primary_plane, pt));
      max_dep = std::max(max_dep, dep);

      if (!touches_floor && dep <= touch_height_limit) {
        for (int dx = -2; dx <= 2 && !touches_floor; ++dx) {
          for (int dy = -2; dy <= 2; ++dy) {
            if (flat_cells.count({cell.first + dx, cell.second + dy})) {
              touches_floor = true;
              break;
            }
          }
        }
      }

      for (int dx = -2; dx <= 2; ++dx) {
        for (int dy = -2; dy <= 2; ++dy) {
          if (dx == 0 && dy == 0) continue;
          const Cell neighbor{cell.first + dx, cell.second + dy};
          const auto found = remaining.find(neighbor);
          if (found != remaining.end()) {
            component.push_back(found->first);
            comp_points.push_back(found->second);
            remaining.erase(found);
          }
        }
      }
    }

    bool blind_spot_join = false;
    if (!touches_floor && inner_r > 0.05 && inner_r <= settings.blind_spot_max_first_range_m) {
      const double ux = inner_pt.x / inner_r;
      const double uy = inner_pt.y / inner_r;
      const double dir_slope = da * ux + db * uy;
      if (std::abs(dir_slope) >= settings.min_ramp_slope) {
        const double r_toe = -dc / dir_slope;
        const double max_toe = std::min(settings.blind_spot_max_toe_range_m, inner_r);
        blind_spot_join = (r_toe >= settings.min_toe_range_m && r_toe <= max_toe);
      }
    }

    if ((touches_floor || blind_spot_join) && component.size() >= min_cells &&
        outer_r - inner_r >= settings.min_ramp_span_m && max_dep >= 0.09) {
      accepted.insert(component.begin(), component.end());
    }
  }

  // RS-Lidar-16 has up to a ~3.7 m radial ring gap between the -5 deg (5.6 m)
  // and -3 deg (9.3 m) beams. Once a floor-anchored ramp component is verified,
  // include farther coplanar rings in the same azimuth sector across that gap.
  if (!accepted.empty()) {
    std::map<int, double> sector_max_r;
    for (const Cell& c : accepted) {
      const auto it = inlier_cells.find(c);
      if (it == inlier_cells.end()) continue;
      const double r = std::hypot(it->second.x, it->second.y);
      const int sec = static_cast<int>(std::floor(std::atan2(it->second.y, it->second.x) * 6.0));
      for (int ds = -1; ds <= 1; ++ds) {
        auto& cur_max = sector_max_r[sec + ds];
        cur_max = std::max(cur_max, r);
      }
    }
    for (const auto& kv : inlier_cells) {
      if (accepted.count(kv.first)) continue;
      const double r = std::hypot(kv.second.x, kv.second.y);
      const int sec = static_cast<int>(std::floor(std::atan2(kv.second.y, kv.second.x) * 6.0));
      const auto found = sector_max_r.find(sec);
      if (found != sector_max_r.end() && r > found->second && r - found->second <= 4.2) {
        accepted.insert(kv.first);
      }
    }
  }
  return accepted;
}

}  // namespace lite2_ramp
