// Offline geometry test for traversable ramp and landing classification up to 0.50 slope.
// Build (from the package root): g++ -std=c++11 -O2 -Iinclude test/ramp_profile_test.cpp -o ramp_profile_test
#include "octomap_server/ramp_profile.hpp"

#include <cassert>
#include <cmath>
#include <iostream>
#include <map>
#include <set>
#include <vector>

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kBaseHeight = 0.372;
constexpr double kSensorOffsetX = 0.243;
constexpr double kSensorOffsetZ = 0.058;

using lite2_ground::Kind;
using lite2_ground::Plane;
using lite2_ground::Point;
using lite2_ramp::Cell;
using lite2_ramp::Settings;

// Ray-trace RS-Lidar-16's 16 vertical beams (-15..+15 deg, 2 deg step) in the
// gravity-aligned `level` frame (origin at base_link, floor at z = -kBaseHeight).
template <typename HeightFn>
std::vector<Point> simulate_lidar_scan(HeightFn surface_z, double max_range = 11.5,
                                       bool voxel_downsample = false) {
  std::vector<Point> raw;
  const double sx = kSensorOffsetX;
  const double sz = kSensorOffsetZ;
  for (int beam = 0; beam < 16; ++beam) {
    const double elev = (-15.0 + 2.0 * beam) * kPi / 180.0;
    const double ce = std::cos(elev);
    const double se = std::sin(elev);
    for (int az_deg = 0; az_deg < 360; ++az_deg) {
      const double az = az_deg * kPi / 180.0;
      const double dx = ce * std::cos(az);
      const double dy = ce * std::sin(az);
      const double dz = se;
      // March along ray to find first intersection with z <= surface_z(x, y).
      for (double t = 0.45; t <= max_range; t += 0.02) {
        const double x = sx + t * dx;
        const double y = t * dy;
        const double z = sz + t * dz;
        if (z <= surface_z(x, y)) {
          raw.push_back(Point{x, y, z});
          break;
        }
      }
    }
  }
  if (!voxel_downsample) return raw;

  // 0.15 m voxel centroid downsampling matching PrefilteringNodelet.
  struct Acc {
    double sx = 0.0, sy = 0.0, sz = 0.0;
    std::size_t n = 0;
  };
  struct VoxelKey {
    int ix, iy, iz;
    bool operator<(const VoxelKey& o) const {
      if (ix != o.ix) return ix < o.ix;
      if (iy != o.iy) return iy < o.iy;
      return iz < o.iz;
    }
  };
  std::map<VoxelKey, Acc> grid;
  for (const auto& p : raw) {
    VoxelKey k{static_cast<int>(std::floor(p.x / 0.15)),
               static_cast<int>(std::floor(p.y / 0.15)),
               static_cast<int>(std::floor(p.z / 0.15))};
    Acc& a = grid[k];
    a.sx += p.x;
    a.sy += p.y;
    a.sz += p.z;
    ++a.n;
  }
  std::vector<Point> out;
  out.reserve(grid.size());
  for (const auto& kv : grid) {
    const Acc& a = kv.second;
    out.push_back(Point{a.sx / a.n, a.sy / a.n, a.sz / a.n});
  }
  return out;
}

std::size_t count_obstacles_with_ramp(const std::vector<Point>& points,
                                      const Plane& floor_plane,
                                      const Plane* ramp_plane_opt,
                                      const Settings& ramp_settings) {
  const lite2_ground::Settings band;
  const double max_r = ramp_settings.voxelized ? 12.5 : 5.5;
  const auto radial_lines =
      lite2_ramp::fit_radial_ramps(points, floor_plane, ramp_settings, max_r, 1.50);

  std::set<Cell> ramp_cells;
  if (ramp_plane_opt != nullptr) {
    std::set<Cell> flat_cells;
    std::map<Cell, Point> inliers;
    for (const auto& p : points) {
      const double r = std::hypot(p.x, p.y);
      if (r < 0.45 || r > max_r) continue;
      const Cell c = lite2_ramp::grid_cell(p.x, p.y);
      if (std::abs(lite2_ground::height_above(floor_plane, p)) <= 0.04) {
        flat_cells.insert(c);
      }
      if (std::abs(lite2_ground::height_above(*ramp_plane_opt, p)) <= 0.04 &&
          std::abs(lite2_ground::height_above(floor_plane, p)) >= 0.045) {
        inliers.emplace(c, p);
      }
    }
    ramp_cells = lite2_ramp::filter_ramp_cells(
        inliers, flat_cells, floor_plane, *ramp_plane_opt, ramp_settings);
  }

  std::size_t obstacles = 0;
  for (const auto& p : points) {
    if (ramp_plane_opt != nullptr && ramp_cells.count(lite2_ramp::grid_cell(p.x, p.y))) {
      if (lite2_ground::classify_point(p, *ramp_plane_opt, band) == Kind::Obstacle) {
        ++obstacles;
      }
      continue;
    }
    const double r = std::hypot(p.x, p.y);
    lite2_ramp::Line matched;
    if (lite2_ramp::lookup_radial_line(
            radial_lines, lite2_ramp::radial_cell(p.x, p.y, r, ramp_settings.voxelized),
            ramp_settings.voxelized, matched)) {
      if (lite2_ramp::classify_on_line(p, floor_plane, matched, band) == Kind::Obstacle) {
        ++obstacles;
      }
      continue;
    }
    if (lite2_ground::classify_point(p, floor_plane, band) == Kind::Obstacle) {
      ++obstacles;
    }
  }
  return obstacles;
}

}  // namespace

int main() {
  const Plane flat_floor{0.0, 0.0, -kBaseHeight};
  Settings voxel_settings;
  voxel_settings.max_ramp_slope = 0.50;
  voxel_settings.voxelized = true;

  Settings dense_settings = voxel_settings;
  dense_settings.voxelized = false;

  // 1. 0.50 slope (26.57 deg) starting inside the lidar blind spot (x = 1.0 m)
  // and leveling onto an upper landing at z = +1.0 m (x >= 3.0 m): zero obstacles
  // in both 0.15 m voxelized (octomap_server) and dense (local_terrain_classifier).
  {
    auto surface = [](double x, double /*y*/) {
      if (x <= 1.0) return -kBaseHeight;
      if (x <= 3.0) return -kBaseHeight + 0.50 * (x - 1.0);
      return -kBaseHeight + 1.00;
    };
    const Plane ramp_plane{0.50, 0.0, -kBaseHeight - 0.50 * 1.0};
    const auto vox_scan = simulate_lidar_scan(surface, 11.5, true);
    const auto dense_scan = simulate_lidar_scan(surface, 4.0, false);
    const std::size_t vox_obs =
        count_obstacles_with_ramp(vox_scan, flat_floor, &ramp_plane, voxel_settings);
    const std::size_t dense_obs =
        count_obstacles_with_ramp(dense_scan, flat_floor, &ramp_plane, dense_settings);
    std::cout << "blind_spot_ramp_0.50: vox_obs=" << vox_obs << " dense_obs=" << dense_obs << "\n";
    assert(vox_obs == 0);
    assert(dense_obs == 0);
  }

  // 1b. Bounded-width course ramp (|y| <= 1.2 m, 0.50 slope starting at x = 0.9 m
  // inside blind spot, surrounded by flat floor outside |y| > 1.2 m).
  {
    auto course_ramp = [](double x, double y) {
      if (std::abs(y) > 1.2 || x <= 0.9) return -kBaseHeight;
      if (x <= 2.9) return -kBaseHeight + 0.50 * (x - 0.9);
      return -kBaseHeight + 1.00;
    };
    const Plane ramp_plane{0.50, 0.0, -kBaseHeight - 0.50 * 0.9};
    const auto vox_scan = simulate_lidar_scan(course_ramp, 11.5, true);
    const auto dense_scan = simulate_lidar_scan(course_ramp, 4.0, false);
    const std::size_t vox_obs =
        count_obstacles_with_ramp(vox_scan, flat_floor, &ramp_plane, voxel_settings);
    const std::size_t dense_obs =
        count_obstacles_with_ramp(dense_scan, flat_floor, &ramp_plane, dense_settings);
    std::cout << "course_ramp_0.50: vox_obs=" << vox_obs << " dense_obs=" << dense_obs << "\n";
    assert(vox_obs == 0);
    assert(dense_obs == 0);
  }

  // 2. Far 0.45 slope starting at x = 4.5 m (beyond the old 4.0 m cutoff!) with
  // upper landing at x >= 7.0 m: must not bake black obstacle rings into /projected_map.
  {
    auto surface = [](double x, double /*y*/) {
      if (x <= 4.5) return -kBaseHeight;
      if (x <= 7.0) return -kBaseHeight + 0.45 * (x - 4.5);
      return -kBaseHeight + 0.45 * 2.5;
    };
    const Plane ramp_plane{0.45, 0.0, -kBaseHeight - 0.45 * 4.5};
    const auto vox_scan = simulate_lidar_scan(surface, 11.5, true);
    const std::size_t vox_obs =
        count_obstacles_with_ramp(vox_scan, flat_floor, &ramp_plane, voxel_settings);
    std::cout << "far_ramp_0.45: vox_obs=" << vox_obs << "\n";
    assert(vox_obs == 0);
  }

  // 3. Steep slope (0.70 > max_ramp_slope=0.50) must STILL be rejected and marked as obstacle.
  {
    auto steep = [](double x, double /*y*/) {
      if (x <= 1.8) return -kBaseHeight;
      return -kBaseHeight + 0.70 * (x - 1.8);
    };
    const Plane steep_plane{0.70, 0.0, -kBaseHeight - 0.70 * 1.8};
    const auto vox_scan = simulate_lidar_scan(steep, 8.0, true);
    const std::size_t vox_obs =
        count_obstacles_with_ramp(vox_scan, flat_floor, &steep_plane, voxel_settings);
    std::cout << "steep_0.70_blocked: vox_obs=" << vox_obs << "\n";
    assert(vox_obs > 20);
  }

  // 4. Flat 0.25 m platform/step beside/ahead of robot (x = 1.5..3.5 m, |y| <= 1.0 m)
  // must NEVER be mistaken for a ramp, even if riser points are missing.
  {
    std::vector<Point> points;
    // Flat floor rings around robot
    for (double r = 1.8; r <= 6.0; r += 0.4) {
      for (int deg = 60; deg < 300; deg += 5) {
        const double a = deg * kPi / 180.0;
        points.push_back(Point{r * std::cos(a), r * std::sin(a), -kBaseHeight});
      }
    }
    // Floor hit before step at x = 1.8 m, then missing riser, then flat top z = +0.25 m
    for (double y = -0.6; y <= 0.6 + 1e-9; y += 0.15) {
      points.push_back(Point{1.80, y, -kBaseHeight});
    }
    std::size_t platform_pts = 0;
    for (double x = 2.40; x <= 3.60 + 1e-9; x += 0.25) {
      for (double y = -0.6; y <= 0.6 + 1e-9; y += 0.15) {
        points.push_back(Point{x, y, -kBaseHeight + 0.25});
        ++platform_pts;
      }
    }
    const Plane fake_platform_plane{0.0, 0.0, -kBaseHeight + 0.25};
    const std::size_t obs =
        count_obstacles_with_ramp(points, flat_floor, &fake_platform_plane, voxel_settings);
    std::cout << "missing_riser_platform_blocked: obs=" << obs << "/" << platform_pts << "\n";
    assert(obs == platform_pts);
  }

  // 5. Real obstacle (0.30 m tall box) sitting ON a 0.45 ramp must still block,
  // while the surrounding ramp stays free.
  {
    auto ramp_only = [](double x, double /*y*/) {
      if (x <= 1.2) return -kBaseHeight;
      return -kBaseHeight + 0.45 * (x - 1.2);
    };
    const Plane ramp_plane{0.45, 0.0, -kBaseHeight - 0.45 * 1.2};
    auto points = simulate_lidar_scan(ramp_only, 6.0, true);
    std::size_t box_pts = 0;
    for (double x = 2.2; x <= 2.5 + 1e-9; x += 0.10) {
      for (double y = -0.2; y <= 0.2 + 1e-9; y += 0.10) {
        points.push_back(Point{x, y, ramp_only(x, y) + 0.30});
        ++box_pts;
      }
    }
    const std::size_t obs =
        count_obstacles_with_ramp(points, flat_floor, &ramp_plane, voxel_settings);
    std::cout << "box_on_ramp: obs=" << obs << "/" << box_pts << "\n";
    assert(obs == box_pts);
  }

  // 6. Robot already climbing a 0.45 ramp (primary_plane IS the ramp) looking
  // ahead at the flat upper landing (world slope 0.0 <= 0.50, relative slope -0.45):
  // landing must classify as traversable ground, not an obstacle or drop.
  {
    const Plane on_ramp{0.45, 0.0, -kBaseHeight};
    const Plane top_landing{0.0, 0.0, -kBaseHeight + 0.45 * 1.8};
    std::vector<Point> points;
    for (double x = -2.5; x <= 3.5 + 1e-9; x += 0.20) {
      for (double y = -1.5; y <= 1.5 + 1e-9; y += 0.20) {
        const double r = std::hypot(x, y);
        if (r < 0.6) continue;
        const double z = (x <= 1.8) ? (-kBaseHeight + 0.45 * x) : (-kBaseHeight + 0.45 * 1.8);
        points.push_back(Point{x, y, z});
      }
    }
    const std::size_t obs =
        count_obstacles_with_ramp(points, on_ramp, &top_landing, voxel_settings);
    std::cout << "on_ramp_to_landing: obs=" << obs << "\n";
    assert(obs == 0);
  }

  std::cout << "RAMP_PROFILE_TESTS_PASSED\n";
  return 0;
}
