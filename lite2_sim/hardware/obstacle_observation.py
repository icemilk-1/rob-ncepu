"""Organized depth/lidar returns to finite local obstacle coverage, Python 3.6.

Columns contain sensor-frame xyz returns at one azimuth. Missing/NaN/infinite
returns create no free-space evidence. The supplied rigid sensor_to_base matrix
and upward floor plane belong to the source frame's time. The caller must align
the cloud to the current base frame before calling this function if the robot
moved. `received` is that observation's event time on the onboard monotonic clock,
including device age, rather than the adapter's publication time.

The verified sensor model specifies the minimum detectable vertical height and
horizontal width of obstacles within its declared height/range band. Actual ray
spacing, return limits and floor uncertainty are checked for each radial region.
Coverage uses separate annular quadrilaterals. It never fills holes with a hull.
This expresses a measured finite detection capability, not complete visibility
of every point in a volume. These minimum detectable dimensions must be accepted
by the task's obstacle calibration before guard_velocity permits movement.
"""
import math

try:
    from .obstacle_guard import project_obstacles
except ImportError:
    from obstacle_guard import project_obstacles


def _number(value):
    return (isinstance(value, (int, float)) and not isinstance(value, bool)
            and math.isfinite(value))


def _transform(matrix):
    if (not isinstance(matrix, (list, tuple)) or len(matrix) != 4
            or any(not isinstance(row, (list, tuple)) or len(row) != 4
                   or not all(_number(value) for value in row) for row in matrix)):
        raise ValueError("invalid_transform")
    if any(abs(matrix[3][i] - value) > 1e-8 for i, value in enumerate((0, 0, 0, 1))):
        raise ValueError("invalid_transform")
    for i in range(3):
        for j in range(3):
            product = sum(matrix[k][i] * matrix[k][j] for k in range(3))
            if abs(product - (1 if i == j else 0)) > 1e-6:
                raise ValueError("invalid_transform_rotation")
    a, b, c = [row[:3] for row in matrix[:3]]
    determinant = (a[0] * (b[1] * c[2] - b[2] * c[1])
                   - a[1] * (b[0] * c[2] - b[2] * c[0])
                   + a[2] * (b[0] * c[1] - b[1] * c[0]))
    if determinant < 0.999999:
        raise ValueError("invalid_transform_rotation")
    return tuple(row[3] for row in matrix[:3])


def _validate_model(model, floor):
    if not isinstance(model, dict) or model.get("verified") is not True:
        raise ValueError("unverified_sensor_model")
    keys = ("minimum_obstacle_height_m", "minimum_obstacle_width_m",
            "max_angular_gap_rad", "min_range_m", "max_range_m",
            "radial_step_m", "sensor_timeout_s", "obstacle_max_height_m")
    if not all(_number(model.get(key)) and model[key] > 0 for key in keys):
        raise ValueError("invalid_sensor_model")
    if (model["max_range_m"] <= model["min_range_m"]
            or model["max_angular_gap_rad"] > math.pi / 4
            or model["max_range_m"] / model["radial_step_m"] > 256):
        raise ValueError("invalid_sensor_model_bounds")
    if (not isinstance(floor, dict) or floor.get("verified") is not True
            or not _number(floor.get("uncertainty_m")) or floor["uncertainty_m"] < 0):
        raise ValueError("unverified_floor")
    band = (floor["uncertainty_m"], model["obstacle_max_height_m"])
    # Reuse the gate's numerical plane validation and height projection.
    project_obstacles([], floor.get("plane"), band)
    return band


def _column_intervals(beams, origin_height, model, floor_uncertainty):
    intervals = []
    lower = model["min_range_m"]
    maximum = model["max_range_m"]
    step = model["radial_step_m"]
    upper_height = model["obstacle_max_height_m"]
    while lower < maximum - 1e-10:
        upper = min(maximum, lower + step)
        active = [(distance, slope) for distance, slope in beams if distance >= upper]
        if active:
            midpoint = (lower + upper) * 0.5
            heights = sorted([0.0, upper_height] + [
                min(upper_height, max(0.0, origin_height + slope * midpoint))
                for _, slope in active])
            gap = max(b - a for a, b in zip(heights, heights[1:]))
            # Ray height changes linearly with radial distance. This Lipschitz
            # allowance covers the full interval between sampled radial bounds.
            allowance = max(abs(slope) for _, slope in active) * (upper - lower)
            observed = gap + allowance + 2 * floor_uncertainty < model["minimum_obstacle_height_m"]
        else:
            observed = False
        intervals.append(observed)
        lower = upper
    return intervals


def cloud_observation(columns, sensor_to_base, floor, model, received, now):
    """Return an observation consumed by obstacle_guard, with explicit failure.

    `model.verified` denotes the externally validated detection/TF model. This
    function never promotes it to verified. Inputs are bounded to 4096 columns,
    256 rows per column, 128 output regions and 2048 occupied points.
    """
    empty = dict(valid=False, frame="base_link", received=received,
                 points=[], reason="invalid_input")
    try:
        band = _validate_model(model, floor)
        origin = _transform(sensor_to_base)
        if (not _number(now) or not _number(received)
                or not 0 < received <= now
                or now - received > model["sensor_timeout_s"]):
            raise ValueError("stale_or_invalid_source_time")
        if not isinstance(columns, (list, tuple)) or not 2 <= len(columns) <= 4096:
            raise ValueError("invalid_cloud_columns")
        plane = floor["plane"]
        origin_height = sum(a * b for a, b in zip(plane[:3], origin)) + plane[3]
        descriptors, occupied = [], []
        invalid_count = 0
        previous_angle = None
        for column in columns:
            if not isinstance(column, (list, tuple)) or len(column) > 256:
                raise ValueError("invalid_cloud_rows")
            points, beams, angles = [], [], []
            for point in column:
                if (not isinstance(point, (list, tuple)) or len(point) != 3
                        or not all(_number(value) for value in point)):
                    invalid_count += 1
                    continue
                base = tuple(sum(sensor_to_base[row][axis] * point[axis] for axis in range(3))
                             + origin[row] for row in range(3))
                dx, dy = base[0] - origin[0], base[1] - origin[1]
                distance = math.hypot(dx, dy)
                if distance < 1e-8:
                    invalid_count += 1
                    continue
                height = sum(a * b for a, b in zip(plane[:3], base)) + plane[3]
                if distance > model["max_range_m"]:
                    # The physical return still establishes a finite ray up to
                    # the configured range, without treating no-return as valid.
                    clipped = model["max_range_m"]
                else:
                    clipped = distance
                beams.append((clipped, (height - origin_height) / distance))
                angles.append(math.atan2(dy, dx))
                points.append(base)
            projected = project_obstacles(points, plane, band)["points"]
            occupied.extend(projected)
            if not angles:
                descriptors.append(None)
                continue
            angle = math.atan2(sum(math.sin(a) for a in angles), sum(math.cos(a) for a in angles))
            if previous_angle is not None:
                while angle < previous_angle - math.pi:
                    angle += 2 * math.pi
                while angle > previous_angle + math.pi:
                    angle -= 2 * math.pi
                if angle <= previous_angle:
                    raise ValueError("cloud_columns_not_in_azimuth_order")
            previous_angle = angle
            spread = max(abs(math.atan2(math.sin(a - angle), math.cos(a - angle))) for a in angles)
            intervals = _column_intervals(beams, origin_height, model, floor["uncertainty_m"])
            descriptors.append((angle, spread, intervals))
        # Exact duplicate hits can be removed without changing occupied geometry.
        occupied = sorted(set(occupied))
        if len(occupied) > 2048:
            raise ValueError("too_many_obstacle_points")
        regions = []
        stride = max(1, int(math.ceil((len(columns) - 1) / 64.0)))
        for start in range(0, len(descriptors) - 1, stride):
            end = min(len(descriptors) - 1, start + stride)
            group = descriptors[start:end + 1]
            if any(item is None for item in group):
                continue
            angular_gap = max(b[0] - a[0] + a[1] + b[1] for a, b in zip(group, group[1:]))
            if angular_gap > model["max_angular_gap_rad"]:
                continue
            angle0, angle1 = group[0][0], group[-1][0]
            if not 0 < angle1 - angle0 < math.pi / 2:
                continue
            radial_count = min(len(item[2]) for item in group)
            good = []
            for index in range(radial_count):
                r0 = model["min_range_m"] + index * model["radial_step_m"]
                r1 = min(model["max_range_m"], r0 + model["radial_step_m"])
                good.append(all(item[2][index] for item in group)
                            and r1 * angular_gap < model["minimum_obstacle_width_m"])
            index = 0
            while index < len(good):
                if not good[index]:
                    index += 1
                    continue
                first = index
                while index < len(good) and good[index]:
                    index += 1
                r0 = model["min_range_m"] + first * model["radial_step_m"]
                r1 = min(model["max_range_m"], model["min_range_m"] + index * model["radial_step_m"])
                # A chord at radius r0 would intrude into the sensor blind zone.
                inner = r0 / math.cos((angle1 - angle0) * 0.5)
                if inner >= r1:
                    continue
                region = [(origin[0] + radius * math.cos(angle),
                           origin[1] + radius * math.sin(angle))
                          for radius, angle in ((inner, angle0), (r1, angle0),
                                                (r1, angle1), (inner, angle1))]
                regions.append(region)
        if not regions:
            raise ValueError("insufficient_ray_height_or_angular_coverage")
        if len(regions) > 128:
            raise ValueError("too_many_observed_regions")
        return dict(valid=True, frame="base_link", received=received, points=occupied,
                    ray_coverage=dict(model="finite_ray_regions_v1", verified=True,
                        minimum_obstacle_height_m=model["minimum_obstacle_height_m"],
                        minimum_obstacle_width_m=model["minimum_obstacle_width_m"], regions=regions),
                    diagnostics=dict(invalid_samples=invalid_count, columns=len(columns)))
    except (TypeError, ValueError, OverflowError) as error:
        empty["reason"] = str(error)
        return empty
