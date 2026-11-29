#pragma once
// Ground-relative band for one lidar scan. Pure C++14, no ROS or PCL.
//
// The floor plane fitted from the scan itself absorbs rigid tilt (mount pitch,
// map tilt). What it cannot absorb is the part of the error that changes across
// the sweep: while the body pitches, a beam's height error grows with its
// range, so at 9 m a 2.5 degree excursion puts floor returns 0.4 m off the
// fitted plane. An absolute map-Z window then turns those far floor rings into
// obstacles. Widen the ground band with range instead: the tolerance grows by
// `tolerance_slope_per_m` per metre, which is the same linear form the error
// has, and the band stays narrow close to the robot where low obstacles matter.
//
// Frame: gravity-aligned, z up, origin at the robot. Only z differences and
// horizontal range are used.
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <vector>

namespace lite2_ground {

struct Point {
  double x, y, z;
};

// Floor plane in the scan frame: z = a*x + b*y + c.
struct Plane {
  double a = 0.0, b = 0.0, c = 0.0;
  Plane() = default;
  Plane(double a_value, double b_value, double c_value) : a(a_value), b(b_value), c(c_value) {}
};

struct Settings {
  double ground_tolerance_m = 0.08;     // band half-width at zero range
  double tolerance_slope_per_m = 0.04;  // widening per metre of horizontal range
  double max_obstacle_height_m = 1.50;  // returns above this are overhead, ignored
  // Lower side: measured downward floor residuals grow with range too
  // (9 m p50 about -0.14 m), but a return far below the fitted plane is a
  // drop-off or a lower level, not floor. Writing it as ground would clear the
  // cell as free and make the drop traversable, so beyond this depth it is
  // ignored (no free evidence at all, like the pre-fix absolute-Z filter).
  double below_ground_tolerance_m = 0.18;
  double below_tolerance_slope_per_m = 0.02;
};

enum class Kind : std::int8_t { Ground = 0, Obstacle = 1, Ignore = 2 };

struct Result {
  std::vector<Kind> kinds;  // one per input point, aligned by index
  std::size_t ground = 0;
  std::size_t obstacle = 0;
  std::size_t ignored = 0;
};

namespace detail {

inline bool finite(double value) { return std::isfinite(value); }

}  // namespace detail

inline void validate(const Plane& plane, const Settings& settings) {
  if (!detail::finite(plane.a) || !detail::finite(plane.b) || !detail::finite(plane.c))
    throw std::invalid_argument("ground plane coefficients must be finite");
  if (!detail::finite(settings.ground_tolerance_m) || settings.ground_tolerance_m <= 0.0)
    throw std::invalid_argument("ground tolerance must be finite and positive");
  if (!detail::finite(settings.tolerance_slope_per_m) || settings.tolerance_slope_per_m < 0.0)
    throw std::invalid_argument("tolerance slope must be finite and nonnegative");
  if (!detail::finite(settings.max_obstacle_height_m) || settings.max_obstacle_height_m <= 0.0)
    throw std::invalid_argument("max obstacle height must be finite and positive");
  if (!detail::finite(settings.below_ground_tolerance_m) ||
      settings.below_ground_tolerance_m <= 0.0)
    throw std::invalid_argument("below-ground tolerance must be finite and positive");
  if (!detail::finite(settings.below_tolerance_slope_per_m) ||
      settings.below_tolerance_slope_per_m < 0.0)
    throw std::invalid_argument("below-ground tolerance slope must be finite and nonnegative");
}

// Height of a point above the plane, measured along z.
inline double height_above(const Plane& plane, const Point& point) {
  return point.z - (plane.a * point.x + plane.b * point.y + plane.c);
}

// Half-width of the ground band at a horizontal range from the robot.
inline double tolerance_at(const Settings& settings, double range) {
  // Protect low obstacles within 6 m, where a 20 cm return used to be
  // integrated as a free ray. Recover the far-ring envelope by 9 m.
  const double effective_range = range <= 6.0 ? range / 3.0 :
      (range < 9.0 ? 2.0 + (range - 6.0) * 7.0 / 3.0 : range);
  return settings.ground_tolerance_m + settings.tolerance_slope_per_m * effective_range;
}

// Depth below the plane that is still floor rather than a drop-off.
inline double below_tolerance_at(const Settings& settings, double range) {
  return settings.below_ground_tolerance_m + settings.below_tolerance_slope_per_m * range;
}

inline Kind classify_point(const Point& point, const Plane& plane, const Settings& settings) {
  const double height = height_above(plane, point);
  const double range = std::hypot(point.x, point.y);
  if (height <= tolerance_at(settings, range)) {
    return height >= -below_tolerance_at(settings, range) ? Kind::Ground : Kind::Ignore;
  }
  if (height <= settings.max_obstacle_height_m) return Kind::Obstacle;
  return Kind::Ignore;
}

inline Result classify(const std::vector<Point>& points, const Plane& plane,
                       const Settings& settings) {
  validate(plane, settings);
  Result result;
  result.kinds.reserve(points.size());
  for (const Point& point : points) {
    if (!detail::finite(point.x) || !detail::finite(point.y) || !detail::finite(point.z)) {
      result.kinds.push_back(Kind::Ignore);
      ++result.ignored;
      continue;
    }
    const Kind kind = classify_point(point, plane, settings);
    result.kinds.push_back(kind);
    if (kind == Kind::Ground)
      ++result.ground;
    else if (kind == Kind::Obstacle)
      ++result.obstacle;
    else
      ++result.ignored;
  }
  return result;
}

}  // namespace lite2_ground
