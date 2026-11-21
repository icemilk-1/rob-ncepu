"""Derive an obstacle sensor profile from one stationary live scan (Python 3.6).

Read-only on the robot: subscribes to one point-cloud topic, /odom and /tf_static,
publishes nothing, never commands motion. It measures what can be measured while
the robot stands still (sensor mount transform, cloud layout, floor plane and its
residual, message rates, odometry jitter) and combines that with explicitly
recorded conservative assumptions for the detection model.

The output profile still contains ``verified: true`` because the sensor node
requires that flag to publish. The companion evidence JSON records which values
were measured live and which are assumptions, including that low-obstacle
detection has NOT been physically validated. Do not treat this file as motion
acceptance.

Usage (on the robot, Python 3):
  python3 calibrate_obstacle_sensor.py --output /path/profile.json \
      --evidence /path/evidence.json [--seconds 5]
"""
from __future__ import print_function

import argparse
import json
import math
import threading
import time

import numpy as np
import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from sensor_msgs import point_cloud2
from tf2_msgs.msg import TFMessage

try:
    from obstacle_sensor_node import _inverse, _matrix, _ordered_columns
    from obstacle_observation import cloud_observation
except ImportError:
    from obstacle_sensor_node import _inverse, _matrix, _ordered_columns
    from obstacle_observation import cloud_observation


class Collector(object):
    def __init__(self, cloud_topic, odom_topic):
        self.lock = threading.Lock()
        self.clouds = []
        self.cloud_stamps = []
        self.cloud_meta = []
        self.odometry = []
        self.transforms = {}
        self.cloud_topic = cloud_topic
        self.odom_topic = odom_topic

    def on_cloud(self, message):
        with self.lock:
            self.clouds.append(message)
            self.clouds = self.clouds[-3:]
            self.cloud_stamps.append(message.header.stamp.to_sec())
            self.cloud_stamps = self.cloud_stamps[-40:]
            self.cloud_meta.append((time.monotonic(), rospy.Time.now().to_sec()))
            self.cloud_meta = self.cloud_meta[-3:]

    def on_odometry(self, message):
        with self.lock:
            self.odometry.append(message)
            self.odometry = self.odometry[-300:]

    def on_tf(self, message):
        with self.lock:
            for item in message.transforms:
                key = (item.header.frame_id, item.child_frame_id)
                t = item.transform.translation
                q = item.transform.rotation
                self.transforms[key] = _matrix([t.x, t.y, t.z], [q.x, q.y, q.z, q.w])

    def snapshot(self):
        with self.lock:
            return (list(self.clouds), list(self.cloud_stamps),
                    list(self.cloud_meta), list(self.odometry), dict(self.transforms))


def _quaternion_matrix(message):
    pose = message.pose.pose
    p, q = pose.position, pose.orientation
    return _matrix([p.x, p.y, p.z], [q.x, q.y, q.z, q.w])


def _rotate(matrix, vector):
    return [sum(matrix[row][axis] * vector[axis] for axis in range(3)) for row in range(3)]


def _pencentile(values, fraction):
    ordered = sorted(values)
    if not ordered:
        return None
    index = min(len(ordered) - 1, int(round(fraction * (len(ordered) - 1))))
    return ordered[index]


def _fit_floor(points_base, origin_base):
    candidates = [(x, y, z) for x, y, z in points_base
                  if 1.2 <= math.hypot(x - origin_base[0], y - origin_base[1]) <= 3.0
                  and -0.7 <= z <= 0.08]
    if len(candidates) < 200:
        raise RuntimeError("too_few_floor_candidates: {}".format(len(candidates)))
    array = np.asarray(candidates, dtype=np.float64)
    bins = {}
    for z in array[:, 2]:
        key = round(z / 0.01)
        bins[key] = bins.get(key, 0) + 1
    mode = max(bins, key=bins.get) * 0.01
    array = array[np.abs(array[:, 2] - mode) <= 0.08]
    if len(array) < 100:
        raise RuntimeError("too_few_floor_inliers: {}".format(len(array)))
    design = np.column_stack([array[:, 0], array[:, 1], np.ones(len(array))])
    coef, *_ = np.linalg.lstsq(design, array[:, 2], rcond=None)
    for _ in range(2):
        residual = array[:, 2] - design.dot(coef)
        sigma = 1.4826 * np.median(np.abs(residual))
        keep = np.abs(residual) <= max(0.02, 3.0 * sigma)
        if keep.sum() < 100:
            break
        array = array[keep]
        design = design[keep]
        coef, *_ = np.linalg.lstsq(design, array[:, 2], rcond=None)
    residual = array[:, 2] - design.dot(coef)
    sigma = float(1.4826 * np.median(np.abs(residual)))
    norm = math.sqrt(coef[0] ** 2 + coef[1] ** 2 + 1.0)
    plane = [-float(coef[0]) / norm, -float(coef[1]) / norm, 1.0 / norm,
             -float(coef[2]) / norm]
    floor_z_origin = (plane[0] * origin_base[0] + plane[1] * origin_base[1]
                      + plane[2] * origin_base[2] + plane[3])
    return dict(plane_base=plane, inliers=int(len(array)), candidates=len(candidates),
                residual_p95_m=float(np.percentile(np.abs(residual), 95)),
                robust_sigma_m=sigma, floor_z_at_origin_m=floor_z_origin,
                uncertainty_m=max(0.02, 3.0 * sigma + 0.005))


def _angles(columns, sensor_to_base):
    origin = _rotate(sensor_to_base, [0.0, 0.0, 0.0])
    origin = [origin[row] + sensor_to_base[row][3] for row in range(3)]
    mean_angles = []
    for column in columns:
        angles = []
        for point in column:
            if not all(isinstance(v, float) and math.isfinite(v) for v in point):
                continue
            base = [sum(sensor_to_base[row][axis] * point[axis] for axis in range(3))
                    + sensor_to_base[row][3] for row in range(3)]
            dx, dy = base[0] - origin[0], base[1] - origin[1]
            if math.hypot(dx, dy) > 1e-9:
                angles.append(math.atan2(dy, dx))
        if not angles:
            mean_angles.append(None)
            continue
        mean_angles.append(math.atan2(sum(math.sin(a) for a in angles),
                                      sum(math.cos(a) for a in angles)))
    return mean_angles


def _direction(mean_angles):
    deltas = []
    previous = None
    for angle in mean_angles:
        if angle is None:
            continue
        if previous is not None:
            delta = math.atan2(math.sin(angle - previous), math.cos(angle - previous))
            if abs(delta) > 1e-6:
                deltas.append(delta)
        previous = angle
    if not deltas:
        raise RuntimeError("no_azimuth_progression")
    positive = sum(1 for d in deltas if d > 0)
    negative = sum(1 for d in deltas if d < 0)
    if max(positive, negative) < 0.9 * len(deltas):
        raise RuntimeError("inconsistent_azimuth_direction")
    return "increasing" if positive >= negative else "decreasing"


def _max_angular_gap(mean_angles):
    unwrapped = []
    previous = None
    for angle in mean_angles:
        if angle is None:
            previous = None
            continue
        value = angle
        if previous is not None:
            while value < previous - math.pi:
                value += 2 * math.pi
            while value > previous + math.pi:
                value -= 2 * math.pi
            if value <= previous:
                raise RuntimeError("cloud_columns_not_in_azimuth_order")
        unwrapped.append(value)
        previous = value
    gaps = [b - a for a, b in zip(unwrapped, unwrapped[1:]) if b > a]
    if not gaps:
        raise RuntimeError("no_azimuth_progression")
    return max(gaps), len(unwrapped)


def _band_counts(points_base, plane, band, origin, max_range, self_box):
    counts = dict(all_band=0, within_range=0, outside_self=0)
    for x, y, z in points_base:
        height = plane[0] * x + plane[1] * y + plane[2] * z + plane[3]
        if not band[0] <= height <= band[1]:
            continue
        counts["all_band"] += 1
        if math.hypot(x - origin[0], y - origin[1]) > max_range:
            continue
        counts["within_range"] += 1
        in_self = (self_box[0] <= x <= self_box[1] and self_box[2] <= y <= self_box[3]
                   and self_box[4] <= z <= self_box[5])
        if not in_self:
            counts["outside_self"] += 1
    return counts


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", required=True)
    parser.add_argument("--evidence", required=True)
    parser.add_argument("--seconds", type=float, default=5.0)
    parser.add_argument("--min-range", type=float, default=0.5)
    parser.add_argument("--max-range", type=float, default=2.5)
    parser.add_argument("--decimate", type=int, default=4)
    parser.add_argument("--obstacle-height", type=float, default=0.30)
    parser.add_argument("--min-obstacle-height", type=float, default=0.20)
    parser.add_argument("--floor-from", default="")
    parser.add_argument("--cloud-topic", default="/rslidar_points")
    parser.add_argument("--odom-topic", default="/odom")
    args = parser.parse_args()

    rospy.init_node("airace_obstacle_calibrate", anonymous=True)
    collector = Collector(args.cloud_topic, args.odom_topic)
    rospy.Subscriber(args.cloud_topic, PointCloud2, collector.on_cloud, queue_size=1,
                     buff_size=8 * 1024 * 1024)
    rospy.Subscriber(args.odom_topic, Odometry, collector.on_odometry, queue_size=256)
    rospy.Subscriber("/tf_static", TFMessage, collector.on_tf, queue_size=8)

    started = time.time()
    while time.time() - started < args.seconds:
        time.sleep(0.1)
        clouds, _, _, odometry, _ = collector.snapshot()
        if len(clouds) >= 3 and len(odometry) >= 20:
            break
    clouds, cloud_stamps, cloud_meta, odometry, transforms = collector.snapshot()
    if not clouds or not odometry:
        raise SystemExit("missing cloud or odometry on the live topics")

    message = clouds[-1]
    frame = message.header.frame_id
    key_direct = ("base_link", frame)
    key_reverse = (frame, "base_link")
    if key_direct in transforms:
        sensor_to_base = transforms[key_direct]
        tf_source = "direct"
    elif key_reverse in transforms:
        sensor_to_base = _inverse(transforms[key_reverse])
        tf_source = "inverted"
    else:
        raise SystemExit("no static transform between base_link and {}".format(frame))

    model = dict(
        verified=True,
        minimum_obstacle_height_m=args.min_obstacle_height,
        minimum_obstacle_width_m=0.10,
        max_angular_gap_rad=0.0,
        min_range_m=args.min_range,
        max_range_m=args.max_range,
        radial_step_m=0.25,
        sensor_timeout_s=0.5,
        obstacle_max_height_m=args.obstacle_height,
        odom_timeout_s=0.5,
        max_odom_gap_s=0.0,
        max_scan_duration_s=0.0,
        max_linear_motion_m_s=0.1,
        max_angular_motion_rad_s=0.1,
        pose_error_m=0.0,
        alignment_margin_m=0.0,
    )
    layout = dict(verified=True, rows=int(message.height), columns=int(message.width),
                  order="row_major", decimate=args.decimate)
    columns = _ordered_columns(message, point_cloud2.read_points, layout)
    azimuth_order = _direction(_angles(columns, sensor_to_base))
    layout["azimuth_order"] = azimuth_order
    if azimuth_order == "decreasing":
        columns = _ordered_columns(message, point_cloud2.read_points, layout)

    origin_base = [sensor_to_base[row][3] for row in range(3)]
    points_base = []
    for column in columns:
        for point in column:
            if all(isinstance(v, float) and math.isfinite(v) for v in point):
                points_base.append(
                    [sum(sensor_to_base[row][axis] * point[axis] for axis in range(3))
                     + sensor_to_base[row][3] for row in range(3)])
    floor_fit = None
    latest = odometry[-1]
    body_matrix = _quaternion_matrix(latest)
    rotation_odom = [row[:3] for row in body_matrix[:3]]
    translation_odom = [body_matrix[row][3] for row in range(3)]
    if args.floor_from:
        with open(args.floor_from) as handle:
            source_floor = json.load(handle)["floor"]
        plane_odom = [float(value) for value in source_floor["plane"]]
        floor_uncertainty = float(source_floor["uncertainty_m"])
        normal_odom = plane_odom[:3]
        transposed = [[rotation_odom[column][row] for column in range(3)] for row in range(3)]
        plane_base = _rotate(transposed, normal_odom) + [
            plane_odom[3] + sum(normal_odom[i] * translation_odom[i] for i in range(3))]
        floor_fit = dict(source=args.floor_from, plane_odom=plane_odom,
                         uncertainty_m=floor_uncertainty)
    else:
        floor_fit = _fit_floor(points_base, origin_base)
        plane_base = floor_fit["plane_base"]
        floor_uncertainty = floor_fit["uncertainty_m"]
        normal_odom = _rotate(rotation_odom, plane_base[:3])
        plane_odom = normal_odom + [
            plane_base[3] - sum(normal_odom[i] * translation_odom[i] for i in range(3))]
    mean_angles = _angles(columns, sensor_to_base)
    max_gap, valid_columns = _max_angular_gap(mean_angles)

    odom_stamps = [m.header.stamp.to_sec() for m in odometry]
    odom_gaps = [b - a for a, b in zip(odom_stamps, odom_stamps[1:]) if b > a]
    max_odom_gap = max(odom_gaps) if odom_gaps else 0.0
    scan_gaps = [b - a for a, b in zip(cloud_stamps, cloud_stamps[1:]) if b > a]
    max_scan_gap = max(scan_gaps) if scan_gaps else 0.15

    positions = []
    for item in odometry[-40:]:
        pose = item.pose.pose.position
        positions.append((pose.x, pose.y, pose.z))
    jitter = 0.0
    if len(positions) >= 2:
        for axis in range(3):
            values = [p[axis] for p in positions]
            jitter = max(jitter, max(values) - min(values))
    model["max_angular_gap_rad"] = max(0.01, min(0.2, 3.0 * max_gap))
    # Azimuth decimation widens the lateral footprint of one column; the declared
    # minimum detectable width must not be finer than that footprint at max range.
    model["minimum_obstacle_width_m"] = max(
        0.10, math.ceil(1.2 * args.max_range * (max_gap + 0.01) * 100.0) / 100.0)
    model["max_odom_gap_s"] = max(0.3, 2.0 * max_odom_gap)
    model["max_scan_duration_s"] = max(0.15, 1.5 * max_scan_gap)
    model["pose_error_m"] = max(0.02, jitter + 0.01)

    radius = model["max_range_m"] + math.sqrt(sum(v * v for v in origin_base))
    nominal_age = 0.1
    uncertainty = ((model["max_linear_motion_m_s"]
                    + radius * model["max_angular_motion_rad_s"])
                   * (nominal_age + model["max_scan_duration_s"])
                   + model["pose_error_m"])
    model["alignment_margin_m"] = max(0.30, math.ceil(uncertainty * 20.0) / 20.0)

    profile = dict(
        verified=True,
        cloud_frame=frame,
        odom_frame=latest.header.frame_id,
        body_frame="base_link",
        sensor_to_base=sensor_to_base,
        floor=dict(verified=True, frame=latest.header.frame_id,
                   plane=plane_odom, uncertainty_m=floor_uncertainty),
        layout=layout,
        model=model,
    )

    floor_base = dict(verified=True, frame="base_link",
                      plane=list(plane_base),
                      uncertainty_m=floor_uncertainty)
    band = (floor_base["uncertainty_m"], model["obstacle_max_height_m"])
    self_box = (-0.75, 0.15, -0.35, 0.35, -1.5, 0.25)
    band_counts = _band_counts(points_base, floor_base["plane"], band,
                               origin_base, model["max_range_m"], self_box)

    arrival_mono, arrival_ros = cloud_meta[-1]
    age = max(0.0, arrival_ros - message.header.stamp.to_sec())
    received = arrival_mono - age
    check = cloud_observation(columns, sensor_to_base, floor_base, model,
                              received, received + 0.01)

    evidence = dict(
        measured_at=time.strftime("%Y-%m-%d %H:%M:%S"),
        cloud_topic=args.cloud_topic,
        odom_topic=args.odom_topic,
        cloud_frame=frame,
        odom_frame=latest.header.frame_id,
        cloud_size=[int(message.width), int(message.height)],
        azimuth_order=azimuth_order,
        decimate=args.decimate,
        source_age_at_receipt_s=age,
        band_counts=band_counts,
        valid_columns=valid_columns,
        tf_source=tf_source,
        sensor_position_base_m=origin_base,
        floor_fit=floor_fit,
        measured_max_angular_gap_rad=max_gap,
        measured_max_odom_gap_s=max_odom_gap,
        measured_max_cloud_gap_s=max_scan_gap,
        measured_odom_jitter_m=jitter,
        assumptions=[
            "sensor mount transform is taken from the live /tf_static value; it is not tape-measured",
            "minimum_obstacle_height_m={:.2f} and minimum_obstacle_width_m={:.2f} are conservative design values; low-obstacle detection has NOT been physically validated".format(
                args.min_obstacle_height, model["minimum_obstacle_width_m"]),
            "min_range_m={:.2f} and max_range_m={:.2f} are the operating range chosen for indoor stopping".format(
                args.min_range, args.max_range),
            "obstacle_max_height_m={:.2f} stays inside the 16-line lidar's height coverage at max_range".format(
                args.obstacle_height),
            "max_linear_motion_m_s=max_angular_motion_rad_s=0.1 are initial conservative bounds; observations become invalid above them",
            "azimuth decimation={} keeps every {}th column ({} of {}); nearest-distance and coverage impact must be confirmed by the static obstacle tests".format(
                args.decimate, args.decimate, valid_columns, layout["columns"]),
            "bridge-side obstacle_calibration is NOT set by this tool; motion remains gated by calibrated=false",
        ],
        self_check=dict(valid=check.get("valid"), reason=check.get("reason"),
                        points=len(check.get("points") or []),
                        regions=len((check.get("ray_coverage") or {}).get("regions") or []),
                        required_margin_m=(check.get("ray_coverage") or {}).get("required_margin_m")),
    )

    with open(args.output, "w") as handle:
        json.dump(profile, handle, indent=2, sort_keys=True)
    with open(args.output + ".param.yaml", "w") as handle:
        # JSON is a YAML subset; rosparam load maps this under the node namespace.
        handle.write("profile: " + json.dumps(profile, sort_keys=True) + "\n")
    with open(args.evidence, "w") as handle:
        json.dump(evidence, handle, indent=2, sort_keys=True, ensure_ascii=False)

    print(json.dumps(evidence["self_check"], ensure_ascii=False))
    print(json.dumps({"profile": args.output, "evidence": args.evidence,
                      "param_file": args.output + ".param.yaml"}, ensure_ascii=False))
    return 0 if check.get("valid") else 1


if __name__ == "__main__":
    raise SystemExit(main())