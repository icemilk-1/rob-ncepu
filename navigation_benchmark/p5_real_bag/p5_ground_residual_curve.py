"""Measure floor residual vs range from a recorded ROS1 bag (read-only).

Per scan: fit the floor plane from near-field returns (0.8-3 m, z -0.75..-0.05
in the cloud frame), take the lowest return per 2-degree azimuth sector as the
ground candidate, and record its height above the fitted plane, binned by
horizontal range (3/6/9 m). The positive tail of those residuals is what the
octomap ground band (ground_tolerance_m + slope * range) must cover; the
negative tail is always classified as ground.

The script also reports odometry speed: a stationary bag only measures static
mount tilt, not the walking sweep distortion, so its curve must not be used to
size the slope for a moving robot.

Usage (needs the optional `rosbags` package; see requirements-test.txt notes):
    python p5_ground_residual_curve.py <bag> [max_scans]

Output is JSON on stdout; nothing is written next to the bag.
"""
from __future__ import print_function

import json
import math
import sys

import numpy as np
from rosbags.rosbag1 import Reader
from rosbags.typesys import Stores, get_typestore

TYPESTORE = get_typestore(Stores.ROS1_NOETIC)
FIELDS = ("x", "y", "z")


def cloud_xyz(msg):
    offsets = {}
    for field in msg.fields:
        if field.name in FIELDS:
            if field.datatype != 7:  # FLOAT32 only
                return None
            offsets[field.name] = int(field.offset)
    if len(offsets) != 3:
        return None
    count = int(msg.width) * int(msg.height)
    if count <= 0 or int(msg.point_step) <= 0:
        return None
    raw = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    usable = (raw.size // int(msg.point_step)) * int(msg.point_step)
    raw = raw[:usable].reshape(-1, int(msg.point_step))
    xyz = np.empty((raw.shape[0], 3), dtype=np.float32)
    for index, name in enumerate(FIELDS):
        start = offsets[name]
        xyz[:, index] = raw[:, start:start + 4].copy().view(np.float32).ravel()
    return xyz


def fit_plane(xyz):
    r = np.hypot(xyz[:, 0], xyz[:, 1])
    near = (r >= 0.8) & (r <= 3.0) & (xyz[:, 2] >= -0.75) & (xyz[:, 2] <= -0.05)
    pts = xyz[near]
    if pts.shape[0] < 100:
        return None
    a = b = c = 0.0
    current = pts
    for _ in range(2):
        design = np.column_stack((current[:, 0], current[:, 1], np.ones(current.shape[0])))
        coef, *_ = np.linalg.lstsq(design, current[:, 2], rcond=None)
        a, b, c = float(coef[0]), float(coef[1]), float(coef[2])
        residual = current[:, 2] - (a * current[:, 0] + b * current[:, 1] + c)
        keep = np.abs(residual) < 0.05
        if keep.sum() < 100:
            break
        current = current[keep]
    if abs(a) > math.tan(math.radians(12)) or abs(b) > math.tan(math.radians(12)):
        return None
    return a, b, c


def ground_candidates(xyz, a, b, c):
    r = np.hypot(xyz[:, 0], xyz[:, 1])
    mask = (r >= 2.5) & (r <= 12.0) & np.isfinite(xyz[:, 2])
    if not mask.any():
        return None
    pts = xyz[mask]
    rr = r[mask]
    azimuth = np.degrees(np.arctan2(pts[:, 1], pts[:, 0]))
    sector = np.floor((azimuth + 180.0) / 2.0).astype(np.int32)
    order = np.lexsort((pts[:, 2], sector))
    sector_sorted = sector[order]
    first = np.ones(sector_sorted.shape[0], dtype=bool)
    first[1:] = sector_sorted[1:] != sector_sorted[:-1]
    lows = pts[order][first]
    low_r = rr[order][first]
    residual = lows[:, 2] - (a * lows[:, 0] + b * lows[:, 1] + c)
    return low_r, residual


def odom_speed(reader):
    connections = [c for c in reader.connections if c.topic == "/odom"]
    if not connections:
        return None
    linear, angular = [], []
    for connection, _timestamp, raw in reader.messages(connections=connections):
        message = TYPESTORE.deserialize_ros1(raw, connection.msgtype)
        twist = message.twist.twist
        linear.append(abs(twist.linear.x))
        angular.append(abs(twist.angular.z))
    if not linear:
        return None
    return {"count": len(linear),
            "abs_vx_p50": float(np.percentile(linear, 50)),
            "abs_vx_p95": float(np.percentile(linear, 95)),
            "abs_wz_p50": float(np.percentile(angular, 50)),
            "abs_wz_p95": float(np.percentile(angular, 95))}


def main():
    bag = sys.argv[1]
    max_scans = int(sys.argv[2]) if len(sys.argv) > 2 else 200
    bins = [("3m", 2.5, 4.5), ("6m", 4.5, 7.5), ("9m", 7.5, 12.0)]
    samples = {name: [] for name, _, _ in bins}
    plane_tilts = []
    used_topic = None

    with Reader(bag) as reader:
        topics = {}
        for connection in reader.connections:
            topics.setdefault(connection.topic, {"type": connection.msgtype,
                                                 "count": connection.msgcount})
        motion = odom_speed(reader)
        cloud_topics = [t for t, meta in topics.items()
                        if meta["type"] == "sensor_msgs/msg/PointCloud2"]
        for candidate in ("/filtered_points", "/rslidar_points", "/velodyne_points"):
            if candidate in cloud_topics:
                used_topic = candidate
                break
        if used_topic is None and cloud_topics:
            used_topic = cloud_topics[0]
        if used_topic is None:
            print(json.dumps({"error": "no PointCloud2 topic"}))
            return 2

        scans = 0
        for connection, _timestamp, raw in reader.messages(
                connections=[c for c in reader.connections if c.topic == used_topic]):
            message = TYPESTORE.deserialize_ros1(raw, connection.msgtype)
            xyz = cloud_xyz(message)
            if xyz is None or xyz.shape[0] < 1000:
                continue
            plane = fit_plane(xyz)
            if plane is None:
                continue
            a, b, c = plane
            plane_tilts.append(math.hypot(a, b))
            result = ground_candidates(xyz, a, b, c)
            if result is not None:
                low_r, residual = result
                for name, lo, hi in bins:
                    mask = (low_r >= lo) & (low_r < hi)
                    if mask.any():
                        values = residual[mask]
                        if values.size > 3000:
                            values = values[:: max(1, values.size // 3000)]
                        samples[name].extend(values.tolist())
            scans += 1
            if scans >= max_scans:
                break

    stationary = (motion is None or (motion["abs_vx_p95"] < 0.05 and motion["abs_wz_p95"] < 0.05))
    report = {
        "bag": bag, "topic": used_topic, "scans": scans,
        "odom": motion,
        "stationary_warning": ("bag has no motion (odom p95 < 0.05 m/s / rad/s): "
                               "the curve only measures static mount tilt and must not "
                               "be used to size ground_tolerance_slope_per_m"
                               if stationary else None),
        "plane_tilt_deg_p50": (float(np.degrees(np.arctan(np.median(plane_tilts))))
                               if plane_tilts else None),
        "bins": {},
    }
    for name, _, _ in bins:
        values = np.asarray(samples[name], dtype=np.float64)
        if values.size == 0:
            report["bins"][name] = {"count": 0}
            continue
        report["bins"][name] = {
            "count": int(values.size),
            "abs_p50": float(np.percentile(np.abs(values), 50)),
            "abs_p95": float(np.percentile(np.abs(values), 95)),
            "abs_p99": float(np.percentile(np.abs(values), 99)),
            "signed_p50": float(np.percentile(values, 50)),
            "signed_p95": float(np.percentile(values, 95)),
        }
    print(json.dumps(report, indent=2, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    sys.exit(main())
