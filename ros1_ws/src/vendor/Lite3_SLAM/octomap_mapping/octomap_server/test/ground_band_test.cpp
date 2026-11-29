// Offline geometry test for the range-adaptive ground band.
// Build (from the package root): g++ -std=c++11 -O2 -Iinclude test/ground_band_test.cpp -o ground_band_test
#include "octomap_server/ground_band.hpp"
#include <cassert>
#include <cmath>
#include <iostream>
#include <vector>

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kSensorHeight = 0.487;  // RS-Lidar-16 mount height above the floor

using lite2_ground::Kind;
using lite2_ground::Plane;
using lite2_ground::Point;
using lite2_ground::Settings;

// RS-Lidar-16's eight downward beams, 360 azimuths each. Only the ground rings
// within 12 m exist, which is why far floor evidence is sparse and a fixed band
// around a fitted plane is the only usable reference there.
std::vector<Point> scan_rings(double tilt_slope, double wave_slope) {
  std::vector<Point> points;
  for (int beam = 0; beam < 16; ++beam) {
    const double elevation = (-15.0 + 2.0 * beam) * kPi / 180.0;
    if (elevation >= 0.0) continue;
    const double range = kSensorHeight / -std::sin(elevation);
    if (range > 12.0) continue;
    for (int azimuth_deg = 0; azimuth_deg < 360; ++azimuth_deg) {
      const double azimuth = azimuth_deg * kPi / 180.0;
      const double x = range * std::cos(elevation) * std::cos(azimuth);
      const double y = range * std::cos(elevation) * std::sin(azimuth);
      const double z = tilt_slope * x + wave_slope * range * std::sin(azimuth);
      points.push_back(Point{x, y, z});
    }
  }
  return points;
}

void expect(const std::vector<Point>& points, const Plane& plane, const Settings& settings,
            std::size_t ground, std::size_t obstacle, std::size_t ignored, const char* label) {
  const auto result = lite2_ground::classify(points, plane, settings);
  std::cout << label << ": ground=" << result.ground << " obstacle=" << result.obstacle
            << " ignored=" << result.ignored << "\n";
  assert(result.ground == ground);
  assert(result.obstacle == obstacle);
  assert(result.ignored == ignored);
}

}  // namespace

int main() {
  const Plane level{0.0, 0.0, 0.0};
  const Settings defaults;

  // Flat floor: every ring is ground.
  const auto flat = scan_rings(0.0, 0.0);
  expect(flat, level, defaults, flat.size(), 0, 0, "flat");

  // A rigid 2.5 degree tilt is absorbed by the plane fitted from the same scan.
  const double tilt = std::tan(2.5 * kPi / 180.0);
  const Plane tilted{tilt, 0.0, 0.0};
  const auto rigid = scan_rings(tilt, 0.0);
  expect(rigid, tilted, defaults, rigid.size(), 0, 0, "rigid_tilt");

  // Sweep motion: the pitch changes while the beam rotates. The measured
  // envelope on real recordings is well under a degree, so the default band
  // covers it in both directions.
  const double wave = std::tan(0.6 * kPi / 180.0);
  const auto sweep = scan_rings(0.0, wave);
  expect(sweep, level, defaults, sweep.size(), 0, 0, "sweep_wave");
  {
    // The pre-fix behaviour: a fixed 3 cm band turns every far ring into
    // obstacles. This is the regression the range-adaptive band removes.
    Settings fixed;
    fixed.ground_tolerance_m = 0.03;
    fixed.tolerance_slope_per_m = 0.0;
    const auto harsh = scan_rings(0.0, std::tan(1.5 * kPi / 180.0));
    const auto legacy = lite2_ground::classify(harsh, level, fixed);
    std::cout << "sweep_wave_fixed_band: obstacle=" << legacy.obstacle << "\n";
    assert(legacy.obstacle > 0);
  }

  // Drop-offs: returns well below the fitted plane are a lower level, not
  // floor; they must not be written as free space.
  {
    std::vector<Point> points = flat;
    points.push_back(Point{2.0, 0.0, -0.45});
    points.push_back(Point{9.0, 0.0, -0.40});
    const auto result = lite2_ground::classify(points, level, defaults);
    std::cout << "drop_off: ignored=" << result.ignored << "\n";
    assert(result.kinds[flat.size()] == Kind::Ignore);
    assert(result.kinds[flat.size() + 1] == Kind::Ignore);
    assert(result.ignored == 2);
  }

  // Measured downward floor residual at 9 m (p50 about -0.14 m) stays ground.
  {
    std::vector<Point> points = flat;
    points.push_back(Point{9.0, 0.0, -0.14});
    const auto result = lite2_ground::classify(points, level, defaults);
    assert(result.kinds.back() == Kind::Ground);
  }

  // A low platform beside the robot: once the floor plane sits on the true
  // floor, the 0.2-0.29 m platform top at close range must be an obstacle.
  // (Keeping the platform top from becoming the plane itself is the second
  // RANSAC pass in OctomapServer and needs a field/replay check.)
  {
    std::vector<Point> points = flat;
    std::size_t tops = 0;
    for (double x = 1.0; x <= 1.6 + 1e-9; x += 0.05) {
      for (double y = -0.3; y <= 0.3 + 1e-9; y += 0.05) {
        points.push_back(Point{x, y, 0.25});
        ++tops;
      }
    }
    const auto result = lite2_ground::classify(points, level, defaults);
    std::size_t top_obstacles = 0;
    for (std::size_t i = points.size() - tops; i < points.size(); ++i)
      top_obstacles += result.kinds[i] == Kind::Obstacle ? 1 : 0;
    std::cout << "platform_top: obstacles=" << top_obstacles << "/" << tops << "\n";
    assert(top_obstacles == tops);
  }

  for (double range = 3.0; range <= 6.0; range += 0.5) {
    assert(lite2_ground::classify_point(Point{range, 0.0, 0.20}, level, defaults)
           == Kind::Obstacle);
  }

  // A near low obstacle stays an obstacle: 0.25 m tall box top at 2 m.
  {
    std::vector<Point> points = flat;
    std::size_t tops = 0;
    for (double x = 1.85; x <= 2.15 + 1e-9; x += 0.05) {
      for (double y = -0.15; y <= 0.15 + 1e-9; y += 0.05) {
        points.push_back(Point{x, y, 0.25});
        ++tops;
      }
    }
    expect(points, level, defaults, flat.size(), tops, 0, "near_low_box");
  }

  // A 2 m wall at 9.3 m: the face above the widened band is still an obstacle,
  // so the projected cell is blocked even though the wall base is centre-band.
  {
    std::vector<Point> points = flat;
    std::size_t expected = 0;
    for (double y = -1.5; y <= 1.5 + 1e-9; y += 0.05) {
      for (double z = 0.6; z <= 1.45 + 1e-9; z += 0.05) {
        points.push_back(Point{9.3, y, z});
        ++expected;
      }
    }
    expect(points, level, defaults, flat.size(), expected, 0, "far_wall");
  }

  // Overhead structure is ignored, not turned into an obstacle.
  {
    std::vector<Point> points = flat;
    points.push_back(Point{2.0, 0.0, 2.2});
    expect(points, level, defaults, flat.size(), 0, 1, "overhead");
  }

  // Non-finite returns are ignored and never counted as ground.
  {
    std::vector<Point> points;
    points.push_back(Point{std::nan(""), 0.0, 0.0});
    points.push_back(Point{1.0, 0.0, std::nan("")});
    expect(points, level, defaults, 0, 0, 2, "nonfinite");
  }

  // The band must widen with range, not stay fixed.
  assert(std::abs(lite2_ground::tolerance_at(defaults, 0.0) - 0.08) < 1e-12);
  assert(lite2_ground::tolerance_at(defaults, 9.3) > 0.43);
  assert(std::abs(lite2_ground::below_tolerance_at(defaults, 0.0) - 0.18) < 1e-12);
  assert(lite2_ground::below_tolerance_at(defaults, 9.3) > 0.35);

  // Invalid settings are rejected instead of silently classifying nothing.
  {
    Settings bad;
    bad.ground_tolerance_m = 0.0;
    bool thrown = false;
    try {
      lite2_ground::classify({}, level, bad);
    } catch (const std::invalid_argument&) {
      thrown = true;
    }
    assert(thrown);
    Plane broken{std::nan(""), 0.0, 0.0};
    thrown = false;
    try {
      lite2_ground::classify({}, broken, defaults);
    } catch (const std::invalid_argument&) {
      thrown = true;
    }
    assert(thrown);
  }

  std::cout << "GROUND_BAND_TESTS_PASSED\n";
  return 0;
}
