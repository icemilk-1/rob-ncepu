"""Conservative local collision gate; pure Python 3.6, no ROS or hardware I/O.

All coordinates are metres in one *current* base_link frame (x forward, y left).
``observation`` contains ``valid=True``, ``frame='base_link'``, a monotonic
``received`` time, ``points`` (occupied x/y points) and ``coverage`` (a convex
polygon whose complete area/obstacle height band was actually observed). Empty
points never imply free space. Sensor adapters must motion compensate old points,
validate source stamp progression and transform/floor quality, and establish
coverage from valid returns; camera FOV alone is not valid coverage.

Alternatively, ``ray_coverage`` declares individual observed convex regions and
verified minimum detectable obstacle dimensions. Regions retain sensor holes.
This form checks newly swept area outside the current physical footprint, which
can be hidden by the robot itself. Every reported occupied point, including
inside that current footprint, still participates in collision checks.

``calibration`` has no robot-specific defaults. It must contain calibrated=True,
front_m, rear_m, half_width_m (measured rectangular leg/body/rig envelope),
margin_m (localization, range, transform and sampling errors), reaction_time_s,
linear_decel_m_s2, angular_decel_rad_s2 (verified lower bounds while stopping),
max_linear_m_s, max_angular_rad_s, sensor_timeout_s and motion_timeout_s.
``motion`` supplies fresh received, linear_m_s, angular_rad_s. Times share the
same onboard monotonic clock. A frame's device age must be subtracted at receipt.

The gate checks an overapproximation of the complete reaction + braking sweep,
including independent linear/yaw stopping and the measured residual velocity.
It assumes speed cannot grow above max(requested, measured) during that horizon
and verified deceleration bounds hold. It uses the rectangle's rotated convex
envelopes, so can refuse feasible tight turns. It is a stopping gate, not a local
planner, terrain/drop-off detector or a proof of gait/actuator stopping behavior.
Reverse motion requires an explicit calibrated speed limit and verified ray coverage.
"""
import json
import math
import time


DECISION_BUDGET_S = 0.02


class _DecisionExpired(Exception):
    pass


def _number(value):
    return (isinstance(value, (int, float)) and not isinstance(value, bool)
            and math.isfinite(value))


def _fresh(stamp, now, timeout):
    return _number(stamp) and 0 <= now - stamp <= timeout


def _cross(a, b, c):
    return ((b[0] - a[0]) * (c[1] - a[1])
            - (b[1] - a[1]) * (c[0] - a[0]))


def _hull(points):
    points = sorted(set(points))
    lower, upper = [], []
    for point in points:
        while len(lower) >= 2 and _cross(lower[-2], lower[-1], point) <= 0:
            lower.pop()
        lower.append(point)
    for point in reversed(points):
        while len(upper) >= 2 and _cross(upper[-2], upper[-1], point) <= 0:
            upper.pop()
        upper.append(point)
    return lower[:-1] + upper[:-1]


def _inside(point, polygon):
    return all(_cross(polygon[i - 1], polygon[i], point) >= -1e-10
               for i in range(len(polygon)))


def _points(values, check_budget=None):
    if not isinstance(values, (list, tuple)):
        raise ValueError("points must be a sequence")
    points = []
    for point in values:
        if check_budget is not None:
            check_budget()
        if (not isinstance(point, (list, tuple)) or len(point) != 2
                or not all(_number(v) for v in point)):
            raise ValueError("nonfinite or malformed point")
        points.append((float(point[0]), float(point[1])))
    return points


def _convex_polygon(values, check_budget=None):
    polygon = _points(values, check_budget)
    if not 3 <= len(polygon) <= 64 or len(set(polygon)) != len(polygon):
        raise ValueError("invalid_coverage")
    hull = _hull(polygon)
    if len(hull) != len(polygon):
        raise ValueError("invalid_coverage")
    for ordered in (polygon, list(reversed(polygon))):
        start = ordered.index(hull[0])
        if hull == ordered[start:] + ordered[:start]:
            return hull
    raise ValueError("invalid_coverage")


def _ray_regions(value, check_budget=None):
    if (not isinstance(value, dict) or value.get("verified") is not True
            or value.get("model") != "finite_ray_regions_v1"):
        raise ValueError("unverified_ray_coverage")
    for key in ("minimum_obstacle_height_m", "minimum_obstacle_width_m"):
        if not _number(value.get(key)) or value[key] <= 0:
            raise ValueError("invalid_detection_model")
    regions = value.get("regions")
    if not isinstance(regions, (list, tuple)) or not 1 <= len(regions) <= 128:
        raise ValueError("invalid_geometry_size")
    return [_convex_polygon(region, check_budget) for region in regions]


def _clip_half_plane(polygon, a, b, keep_inside):
    result = []
    if not polygon:
        return result
    previous = polygon[-1]
    previous_side = _cross(a, b, previous)
    for current in polygon:
        side = _cross(a, b, current)
        previous_kept = previous_side >= 0 if keep_inside else previous_side <= 0
        kept = side >= 0 if keep_inside else side <= 0
        if kept != previous_kept:
            fraction = previous_side / (previous_side - side)
            result.append((previous[0] + fraction * (current[0] - previous[0]),
                           previous[1] + fraction * (current[1] - previous[1])))
        if kept:
            result.append(current)
        previous, previous_side = current, side
    return result


def _area(polygon):
    return abs(sum(polygon[i - 1][0] * polygon[i][1]
                   - polygon[i][0] * polygon[i - 1][1]
                   for i in range(len(polygon)))) * 0.5


def _subtract_region(polygon, region, check_budget):
    """Partition polygon minus a convex observed region without filling holes."""
    outside = []
    remainder = polygon
    for index in range(len(region)):
        check_budget()
        a, b = region[index - 1], region[index]
        piece = _clip_half_plane(remainder, a, b, False)
        if len(piece) >= 3 and _area(piece) > 1e-12:
            outside.append(piece)
        remainder = _clip_half_plane(remainder, a, b, True)
        if len(remainder) < 3:
            break
    return outside


def _new_sweep_observed(polygon, current_body, regions, check_budget):
    remaining = _subtract_region(polygon, current_body, check_budget)
    for region in regions:
        next_remaining = []
        for piece in remaining:
            check_budget()
            next_remaining.extend(_subtract_region(piece, region, check_budget))
            if len(next_remaining) > 128:
                return False
        remaining = next_remaining
        if not remaining:
            return True
    return not remaining


def _trig_bounds(lo, hi, function, offset):
    values = [function(lo), function(hi)]
    start = math.ceil((lo - offset) / math.pi)
    stop = math.floor((hi - offset) / math.pi)
    values.extend(function(offset + index * math.pi)
                  for index in range(start, stop + 1))
    return min(0.0, min(values)), max(0.0, max(values))


def decode_observation(data, now, previous_received=None):
    """Validate a bounded ROS String payload, without refreshing source age.

    ``received`` must be the source observation's monotonic event time on this
    host, adjusted for device age; a transport receipt timestamp is insufficient.
    The producer must assert valid only after checking TF, source-frame sequence,
    motion compensation and full obstacle-height coverage. This decoder cannot
    infer those properties from geometry. Replay/duplicate times are rejected.
    """
    if not isinstance(data, str) or len(data) > 262144:
        raise ValueError("invalid_payload_size")
    def invalid_constant(_value):
        raise ValueError("nonfinite_json")
    value = json.loads(data, parse_constant=invalid_constant)
    if (not isinstance(value, dict) or value.get("valid") is not True
            or value.get("frame") != "base_link"):
        raise ValueError("invalid_observation")
    stamp = value.get("received")
    if not _number(now) or not _number(stamp) or not 0 < stamp <= now:
        raise ValueError("invalid_source_time")
    if previous_received is not None and stamp <= previous_received:
        raise ValueError("replayed_source_time")
    points = value.get("points")
    if not isinstance(points, list) or len(points) > 4096:
        raise ValueError("invalid_geometry_size")
    points = _points(points)
    if "ray_coverage" in value:
        ray = value["ray_coverage"]
        regions = _ray_regions(ray)
        return dict(valid=True, frame="base_link", received=stamp, points=points,
                    ray_coverage=dict(ray, regions=regions))
    hull = _convex_polygon(value.get("coverage"))
    return dict(valid=True, frame="base_link", received=stamp,
                points=points, coverage=hull)


def _sweep(v, requested_w, actual_w, cfg, check_budget, reverse_v=0.0):
    reaction = cfg["reaction_time_s"]
    distance = v * reaction + v * v / (2 * cfg["linear_decel_m_s2"])
    reverse_distance = (reverse_v * reaction
                        + reverse_v * reverse_v / (2 * cfg["linear_decel_m_s2"]))
    angles = [w * reaction + w * abs(w) / (2 * cfg["angular_decel_rad_s2"])
              for w in (requested_w, actual_w)]
    lo, hi = min([0.0] + angles), max([0.0] + angles)
    # Beyond a full turn all orientations/directions are already covered.
    if hi - lo >= 2 * math.pi:
        lo, hi = -math.pi, math.pi
    xmin, xmax = _trig_bounds(lo, hi, math.cos, 0.0)
    ymin, ymax = _trig_bounds(lo, hi, math.sin, math.pi / 2)
    shift_x = (distance * xmin, distance * xmax)
    shift_y = (distance * ymin, distance * ymax)
    if reverse_distance:
        shift_x = (min(0.0, shift_x[0], -reverse_distance * xmax),
                   max(0.0, shift_x[1], -reverse_distance * xmin))
        shift_y = (min(0.0, shift_y[0], -reverse_distance * ymax),
                   max(0.0, shift_y[1], -reverse_distance * ymin))
    radius = math.hypot(max(cfg["front_m"], cfg["rear_m"]), cfg["half_width_m"])
    steps = max(1, int(math.ceil((hi - lo) / 0.05)))
    # Every intermediate orientation lies within this distance of a sampled one.
    padding = cfg["margin_m"] + radius * (hi - lo) / (2 * steps)
    body = [(x, y) for x in (-cfg["rear_m"], cfg["front_m"])
            for y in (-cfg["half_width_m"], cfg["half_width_m"])]
    polygons = []
    for index in range(steps + 1):
        check_budget()
        angle = lo + (hi - lo) * index / steps
        c, s = math.cos(angle), math.sin(angle)
        corners = [(c * x - s * y, s * x + c * y) for x, y in body]
        polygons.append(_hull([
            (x + dx, y + dy) for x, y in corners
            for dx in (shift_x[0] - padding, shift_x[1] + padding)
            for dy in (shift_y[0] - padding, shift_y[1] + padding)]))
    return polygons, max(distance, reverse_distance)


def guard_velocity(request, now, observation, calibration, motion,
                   deadline=None, clock=None):
    """Return (linear, angular, diagnostic). Any unknown safety input yields zero.

    ``diagnostic['reason'] == 'clear'`` alone permits the unchanged request.
    Never ramps, steers, reverses, arms, or sends commands. Call after existing
    ownership/state/mode/TTL gates and before the sole vendor velocity sender.

    Geometry checks a monotonic deadline within its loops and returns zero when
    its 20 ms computation budget expires. A caller may supply an earlier absolute
    deadline and the clock that defines it. This bounds work between sends on the
    production watchdog instead of waiting for an entire slow computation.
    Scheduling pauses remain subject to the execution host's scheduling latency.
    """
    clock = time.monotonic if clock is None else clock
    started = clock()
    if deadline is not None and not _number(deadline):
        return 0.0, 0.0, {"reason": "invalid_deadline"}
    cutoff = started + DECISION_BUDGET_S
    if deadline is not None:
        cutoff = min(cutoff, deadline)

    def check_budget():
        if clock() >= cutoff:
            raise _DecisionExpired()

    try:
        check_budget()
        return _guard_velocity(request, now, observation, calibration, motion, check_budget)
    except _DecisionExpired:
        return 0.0, 0.0, {"reason": "decision_timeout"}


def _guard_velocity(request, now, observation, calibration, motion, check_budget):
    def stop(reason, **extra):
        return 0.0, 0.0, dict(extra, reason=reason)

    if (not isinstance(request, (list, tuple)) or len(request) != 2
            or not all(_number(value) for value in request) or not _number(now)):
        return stop("invalid_command")
    linear, angular = request
    if linear == 0 and angular == 0:
        return stop("stopped")
    if not isinstance(calibration, dict) or calibration.get("calibrated") is not True:
        return stop("uncalibrated")
    required = ("front_m", "rear_m", "half_width_m", "reaction_time_s",
                "linear_decel_m_s2", "angular_decel_rad_s2", "max_linear_m_s",
                "max_angular_rad_s", "sensor_timeout_s", "motion_timeout_s")
    if (not all(_number(calibration.get(key)) and calibration[key] > 0 for key in required)
            or not _number(calibration.get("margin_m")) or calibration["margin_m"] < 0):
        return stop("invalid_calibration")
    reverse_limit = calibration.get("max_reverse_m_s", 0.0)
    if not _number(reverse_limit) or reverse_limit < 0.0:
        return stop("invalid_calibration")
    if linear < 0 and reverse_limit == 0.0:
        return stop("reverse_disabled")
    if (linear < -reverse_limit or linear > calibration["max_linear_m_s"]
            or abs(angular) > calibration["max_angular_rad_s"]):
        return stop("command_out_of_range")
    if (not isinstance(motion, dict)
            or not _fresh(motion.get("received"), now, calibration["motion_timeout_s"])
            or not all(_number(motion.get(key)) for key in ("linear_m_s", "angular_rad_s"))):
        return stop("invalid_motion")
    if motion["linear_m_s"] < 0 and reverse_limit == 0.0:
        return stop("reverse_motion")
    if (motion["linear_m_s"] < -reverse_limit or motion["linear_m_s"] > calibration["max_linear_m_s"]
            or abs(motion["angular_rad_s"]) > calibration["max_angular_rad_s"]):
        return stop("motion_out_of_range")
    if (not isinstance(observation, dict) or observation.get("valid") is not True
            or observation.get("frame") != "base_link"):
        return stop("invalid_observation")
    if not _fresh(observation.get("received"), now, calibration["sensor_timeout_s"]):
        return stop("stale_observation")
    try:
        points = _points(observation.get("points"), check_budget)
        ray = observation.get("ray_coverage")
        reverse_v = max(0.0, -linear, -motion["linear_m_s"])
        if reverse_v and ray is None:
            return stop("insufficient_coverage")
        if ray is not None:
            regions = _ray_regions(ray, check_budget)
            required_margin = ray.get("required_margin_m", 0.0)
            if not _number(required_margin) or required_margin < 0:
                return stop("invalid_alignment_margin")
            if calibration["margin_m"] < required_margin:
                return stop("insufficient_alignment_margin")
            for name, required_name in (("minimum_obstacle_height_m", "obstacle_detection_height_m"),
                                        ("minimum_obstacle_width_m", "obstacle_detection_width_m")):
                required_size = calibration.get(required_name)
                if (not _number(required_size) or required_size <= 0
                        or ray[name] > required_size):
                    return stop("insufficient_detection_resolution")
        else:
            regions = [_convex_polygon(observation.get("coverage"), check_budget)]
    except ValueError as error:
        return stop("invalid_coverage" if str(error) == "invalid_coverage" else "invalid_geometry")
    swept, distance = _sweep(max(0.0, linear, motion["linear_m_s"]), angular,
                             motion["angular_rad_s"], calibration, check_budget, reverse_v)
    current_body = [(-calibration["rear_m"], -calibration["half_width_m"]),
                    (calibration["front_m"], -calibration["half_width_m"]),
                    (calibration["front_m"], calibration["half_width_m"]),
                    (-calibration["rear_m"], calibration["half_width_m"])]
    for polygon in swept:
        check_budget()
        covered = (_new_sweep_observed(polygon, current_body, regions, check_budget)
                   if ray is not None else all(_inside(vertex, regions[0]) for vertex in polygon))
        if not covered:
            return stop("insufficient_coverage", stopping_distance_m=distance)
        for point in points:
            check_budget()
            if _inside(point, polygon):
                return stop("obstacle", stopping_distance_m=distance)
    check_budget()
    return linear, angular, {"reason": "clear", "stopping_distance_m": distance}


def project_obstacles(points_base_xyz, floor_plane, height_band):
    """Filter already transformed depth/lidar samples by a calibrated floor.

    Plane is (nx,ny,nz,offset) with upward unit normal in base_link; height_band
    is (min,max) metres above that plane. This helper does not establish valid
    sensor coverage: no returns, NaNs, occlusions or discarded floor returns are
    never a declaration that a region is free. A floor fit must be independently
    validated before it is passed here; a bad plane may hide true obstacles.
    """
    if (not isinstance(floor_plane, (tuple, list)) or len(floor_plane) != 4
            or not all(_number(value) for value in floor_plane)
            or abs(sum(value * value for value in floor_plane[:3]) - 1) > 1e-3
            or floor_plane[2] < 0.8):
        raise ValueError("require validated upward unit floor plane in base_link")
    if (not isinstance(height_band, (tuple, list)) or len(height_band) != 2
            or not all(_number(value) for value in height_band)
            or not 0 < height_band[0] < height_band[1]):
        raise ValueError("invalid calibrated obstacle height band")
    obstacles, invalid = [], 0
    for point in points_base_xyz:
        if (not isinstance(point, (list, tuple)) or len(point) != 3
                or not all(_number(value) for value in point)):
            invalid += 1
            continue
        height = sum(a * b for a, b in zip(point, floor_plane[:3])) + floor_plane[3]
        if height_band[0] <= height <= height_band[1]:
            obstacles.append((point[0], point[1]))
    return {"points": obstacles, "invalid_samples": invalid}
