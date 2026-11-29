#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""Rebuild a shadow occupancy grid from HDL Graph SLAM keyframe snapshots.

Each snapshot contains the cloud and independently optimized pose for each
graph vertex. The ROS node uses those graph-owned pairs at their scan stamps.
Compatible with Python 2.7 (ROS Melodic) and Python 3.
"""
from __future__ import print_function

import argparse
import glob
import hashlib
import os
import shutil
import sys
import tempfile
import math
import struct
import threading
import time

# Imported as part of the package (tests, `python -m`) the sibling module must be
# resolved relatively: `lite2_sim/hardware` can end up on sys.path via other tools,
# and a bare import would then load a SECOND copy of Keyframe/KeyframeMapBuilder,
# breaking the isinstance gate in KeyframeMapBuilder.upsert. Only in roslaunch
# script mode (`__package__` empty) is the bare top-level import correct.
if __package__:
    from .keyframe_occupancy_rebuild import (
        Keyframe,
        KeyframeMapBuilder,
        compose_pose_2d,
        wrap_rad,
    )
else:
    try:
        from keyframe_occupancy_rebuild import (
            Keyframe,
            KeyframeMapBuilder,
            compose_pose_2d,
            wrap_rad,
        )
    except ImportError:
        from lite2_sim.hardware.keyframe_occupancy_rebuild import (
            Keyframe,
            KeyframeMapBuilder,
            compose_pose_2d,
            wrap_rad,
        )


def quaternion_to_yaw(qx, qy, qz, qw):
    siny_cosp = 2.0 * (float(qw) * float(qz) + float(qx) * float(qy))
    cosy_cosp = 1.0 - 2.0 * (float(qy) * float(qy) + float(qz) * float(qz))
    return math.atan2(siny_cosp, cosy_cosp)


def yaw_to_quaternion(yaw_rad):
    half = 0.5 * float(yaw_rad)
    return (0.0, 0.0, math.sin(half), math.cos(half))


def downsample_body_points(points_xyz, cell_m=0.05, min_z=0.15, max_z=1.5, max_range=12.0):
    """Compact one scan into 2-D grid-quantized obstacle points in body/sensor frame."""
    inv = 1.0 / max(0.01, float(cell_m))
    max_r2 = float(max_range) * float(max_range)
    kept = {}
    for pt in points_xyz:
        px, py, pz = float(pt[0]), float(pt[1]), float(pt[2])
        if (math.isnan(px) or math.isnan(py) or math.isnan(pz)
                or math.isinf(px) or math.isinf(py) or math.isinf(pz)):
            continue
        if pz < min_z or pz > max_z:
            continue
        d2 = px * px + py * py
        if d2 < 1e-6 or d2 > max_r2:
            continue
        key = (int(math.floor(px * inv)), int(math.floor(py * inv)))
        if key not in kept:
            kept[key] = (px, py, pz)
    return list(kept.values())


def extract_xyz_from_pointcloud2(message, point_stride=1):
    """Unpack (x, y, z) float32 points from sensor_msgs/PointCloud2 without numpy/pcl."""
    offsets = {}
    for field in getattr(message, "fields", ()):
        if field.name in ("x", "y", "z") and int(field.datatype) == 7:
            offsets[field.name] = int(field.offset)
    if len(offsets) != 3:
        return []
    point_step = int(message.point_step)
    total_points = int(message.width) * int(message.height)
    if point_step <= 0 or total_points <= 0:
        return []
    endian = ">" if getattr(message, "is_bigendian", False) else "<"
    fx = struct.Struct(endian + "f")
    raw = memoryview(bytearray(message.data))
    ox, oy, oz = offsets["x"], offsets["y"], offsets["z"]
    stride = max(1, int(point_stride))
    points = []
    limit = len(raw)
    for idx in range(0, total_points, stride):
        base = idx * point_step
        if base + max(ox, oy, oz) + 4 > limit:
            break
        points.append((
            fx.unpack_from(raw, base + ox)[0],
            fx.unpack_from(raw, base + oy)[0],
            fx.unpack_from(raw, base + oz)[0],
        ))
    return points


class OnlineKeyframeRebuilder(object):
    """Thread-safe FastSLAM P(m | x_1:t) keyframe accumulator & background rebuilder."""

    def __init__(
        self,
        resolution=0.05,
        max_range=12.0,
        obstacle_min_above_m=0.15,
        obstacle_max_above_m=1.5,
        floor_z=0.0,
        max_keyframes=200,
        keyframe_delta_trans=0.25,
        keyframe_delta_angle=0.26,
        rebuild_trans_thresh_m=0.15,
        rebuild_yaw_thresh_rad=math.radians(5.0),
        min_rebuild_interval_s=3.0,
        sensor_origin=(0.243, 0.0, 0.058),
    ):
        self.resolution = float(resolution)
        self.max_range = float(max_range)
        self.obstacle_min_above_m = float(obstacle_min_above_m)
        self.obstacle_max_above_m = float(obstacle_max_above_m)
        self.floor_z = float(floor_z)
        self.max_keyframes = max(1, int(max_keyframes))
        self.keyframe_delta_trans = max(0.01, float(keyframe_delta_trans))
        self.keyframe_delta_angle = max(0.01, float(keyframe_delta_angle))
        self.rebuild_trans_thresh_m = max(0.01, float(rebuild_trans_thresh_m))
        self.rebuild_yaw_thresh_rad = max(0.005, float(rebuild_yaw_thresh_rad))
        self.min_rebuild_interval_s = max(0.0, float(min_rebuild_interval_s))
        self.sensor_origin = (
            float(sensor_origin[0]),
            float(sensor_origin[1]),
            float(sensor_origin[2]),
        )

        self._lock = threading.RLock()
        self._builder = KeyframeMapBuilder(
            resolution=self.resolution,
            max_range=self.max_range,
            obstacle_min_above_m=self.obstacle_min_above_m,
            obstacle_max_above_m=self.obstacle_max_above_m,
            floor_z=self.floor_z,
            max_keyframes=self.max_keyframes,
        )
        self._odom_poses = {}
        self._next_keyframe_id = 1
        self._last_keyframe_odom = None
        self._map_to_odom = (0.0, 0.0, 0.0)
        self._rebuilt_map_to_odom = (0.0, 0.0, 0.0)
        self._correction_epoch = 0
        self._dirty = False
        self._revision = 0
        self._last_rebuild_s = None
        self._published = None

    @property
    def keyframe_count(self):
        with self._lock:
            return self._builder.keyframe_count

    @property
    def dirty(self):
        with self._lock:
            return self._dirty

    @property
    def revision(self):
        with self._lock:
            return self._revision

    def published(self):
        with self._lock:
            return self._published

    def _should_insert_keyframe(self, odom_pose):
        if self._last_keyframe_odom is None:
            return True
        dx = float(odom_pose[0]) - self._last_keyframe_odom[0]
        dy = float(odom_pose[1]) - self._last_keyframe_odom[1]
        if math.hypot(dx, dy) >= self.keyframe_delta_trans:
            return True
        dyaw = abs(wrap_rad(float(odom_pose[2]) - self._last_keyframe_odom[2]))
        return dyaw >= self.keyframe_delta_angle

    def observe_scan(self, stamp_s, odom_pose, points_xyz, cloud_frame="base_link"):
        """Conditionally insert a compact keyframe when continuous odom motion exceeds delta."""
        odom_tuple = (float(odom_pose[0]), float(odom_pose[1]), wrap_rad(float(odom_pose[2])))
        with self._lock:
            if not self._should_insert_keyframe(odom_tuple):
                return False
        # Downsample outside the lock so callbacks stay sub-millisecond
        compact = downsample_body_points(
            points_xyz,
            cell_m=self.resolution,
            min_z=self.obstacle_min_above_m + self.floor_z,
            max_z=self.obstacle_max_above_m + self.floor_z,
            max_range=self.max_range,
        )
        if not compact:
            return False
        with self._lock:
            if not self._should_insert_keyframe(odom_tuple):
                return False
            kf_id = self._next_keyframe_id
            self._next_keyframe_id += 1
            self._last_keyframe_odom = odom_tuple
            self._odom_poses[kf_id] = odom_tuple
            map_pose = compose_pose_2d(self._map_to_odom, odom_tuple)
            self._builder.upsert(Keyframe(
                keyframe_id=kf_id,
                stamp=float(stamp_s),
                cloud_frame=cloud_frame,
                sensor_origin=self.sensor_origin,
                cloud=compact,
                optimized_pose=map_pose,
                revision=self._revision,
            ))
            # Prune odom_poses for evicted keyframes
            if len(self._odom_poses) > self.max_keyframes:
                live_ids = set(row["id"] for row in self._builder.export_keyframes())
                for old_id in list(self._odom_poses):
                    if old_id not in live_ids:
                        self._odom_poses.pop(old_id, None)
            return True

    def observe_correction(self, tx, ty, yaw_rad, now_s=None):  # noqa: ARG002
        """Record a map->odom graph update and flag rebuild on significant shift."""
        candidate = (float(tx), float(ty), wrap_rad(float(yaw_rad)))
        with self._lock:
            self._map_to_odom = candidate
            dx = candidate[0] - self._rebuilt_map_to_odom[0]
            dy = candidate[1] - self._rebuilt_map_to_odom[1]
            dyaw = abs(wrap_rad(candidate[2] - self._rebuilt_map_to_odom[2]))
            shifted = (math.hypot(dx, dy) >= self.rebuild_trans_thresh_m
                       or dyaw >= self.rebuild_yaw_thresh_rad)
            if shifted and self._builder.keyframe_count > 0:
                self._correction_epoch += 1
                self._dirty = True
                return True
            return False

    def maybe_rebuild(self, now_s, force=False):
        """Run ray-cast rebuild outside _lock when flagged dirty and past cooldown."""
        now_s = float(now_s)
        with self._lock:
            if self._builder.keyframe_count == 0:
                return None
            if not force and not self._dirty:
                return None
            if (not force and self._last_rebuild_s is not None
                    and 0.0 <= now_s - self._last_rebuild_s < self.min_rebuild_interval_s):
                return None
            epoch = self._correction_epoch
            target_m2o = self._map_to_odom
            next_revision = self._revision + 1
            odom_poses = dict(self._odom_poses)
            snapshot_rows = self._builder.export_keyframes()

        worker = KeyframeMapBuilder.from_export(
            snapshot_rows,
            resolution=self.resolution,
            max_range=self.max_range,
            obstacle_min_above_m=self.obstacle_min_above_m,
            obstacle_max_above_m=self.obstacle_max_above_m,
            floor_z=self.floor_z,
            max_keyframes=self.max_keyframes,
        )
        worker.apply_map_to_odom(target_m2o, odom_poses, next_revision)
        grid = worker.rebuild()

        digest = hashlib.sha256(bytes(grid.cells)).hexdigest()[:16]
        with self._lock:
            self._revision = next_revision
            grid.content_revision = self._revision
            grid.map_identity = "kf-rebuild-%d-%s" % (self._revision, digest)
            self._rebuilt_map_to_odom = target_m2o
            self._last_rebuild_s = now_s
            if self._correction_epoch == epoch:
                self._dirty = False
            self._published = grid
            return grid


def read_graph_keyframe(directory):
    """Read one HDL DumpGraph metadata file and its PCL binary XYZ cloud."""
    with open(os.path.join(directory, "data")) as metadata:
        lines = [line.split() for line in metadata]
    fields = {row[0]: row[1:] for row in lines if row}
    sec, nsec = map(int, fields["stamp"])
    offset = lines.index(["estimate"]) + 1
    matrix = [list(map(float, row)) for row in lines[offset:offset + 4]]
    if len(matrix) != 4 or any(len(row) != 4 for row in matrix):
        raise ValueError("invalid HDL keyframe pose matrix")
    if any(math.isnan(v) or math.isinf(v) for row in matrix for v in row):
        raise ValueError("nonfinite HDL keyframe pose")
    pose = matrix[0][3], matrix[1][3], math.atan2(matrix[1][0], matrix[0][0])

    with open(os.path.join(directory, "cloud.pcd"), "rb") as cloud:
        header = {}
        for raw in iter(cloud.readline, b""):
            row = raw.decode("ascii").split()
            if row and not row[0].startswith("#"):
                header[row[0]] = row[1:]
                if row[0] == "DATA":
                    break
        if header.get("DATA") != ["binary"]:
            raise ValueError("expected PCL binary point data")
        names = header["FIELDS"]
        sizes = list(map(int, header["SIZE"]))
        counts = list(map(int, header.get("COUNT", ["1"] * len(names))))
        widths = [size * count for size, count in zip(sizes, counts)]
        xyz = [names.index(axis) for axis in ("x", "y", "z")]
        if any(sizes[i] != 4 or counts[i] != 1 or header["TYPE"][i] != "F" for i in xyz):
            raise ValueError("expected float32 XYZ fields")
        offsets = [sum(widths[:i]) for i in xyz]
        stride = sum(widths)
        count = int(header["POINTS"][0])
        payload = cloud.read()
        if len(payload) != count * stride:
            raise ValueError("truncated HDL keyframe cloud")
    points = (tuple(struct.unpack_from("<f", payload, base + field)[0] for field in offsets)
              for base in range(0, len(payload), stride))
    return int(fields["id"][0]), sec + nsec / 1e9, pose, points


def rebuild_graph_snapshot(directory, builder, sensor_origin, revision, cloud_frame="base_link"):
    frames = sorted(glob.glob(os.path.join(directory, "[0-9]*", "data")))
    if builder.max_keyframes:
        frames = frames[-builder.max_keyframes:]
    for metadata in frames:
        keyframe_id, stamp, pose, points = read_graph_keyframe(os.path.dirname(metadata))
        compact = downsample_body_points(
            points, cell_m=builder.resolution, max_range=builder.max_range,
            min_z=builder.floor_z + builder.obstacle_min_above_m,
            max_z=builder.floor_z + builder.obstacle_max_above_m,
        )
        if compact:
            builder.upsert(Keyframe(keyframe_id, stamp, cloud_frame, sensor_origin,
                                    compact, pose, revision))
    return builder.rebuild() if builder.keyframe_count else None


def run_ros_node():
    import rospy
    import tf
    from geometry_msgs.msg import Point, Pose, Quaternion, TransformStamped
    from hdl_graph_slam.srv import DumpGraph
    from nav_msgs.msg import MapMetaData, OccupancyGrid
    from std_msgs.msg import Header

    rospy.init_node("online_keyframe_rebuild_node")
    output_topic = rospy.get_param("~output_topic", "/airace/rebuilt_map")
    graph_topic = rospy.get_param("~correction_topic", "/hdl_graph_slam/odom2pub")
    dump_service = rospy.get_param("~dump_service", "/hdl_graph_slam/dump")
    sensor_frame = rospy.get_param("~sensor_frame", "rslidar")
    cloud_frame = rospy.get_param("~cloud_frame", "base_link")
    if cloud_frame not in ("base_link", sensor_frame):
        raise ValueError("unsupported HDL keyframe cloud frame: %s" % cloud_frame)
    if rospy.resolve_name(output_topic) == "/projected_map":
        raise ValueError("enable_keyframe_rebuild requires a separate experimental output topic")
    settings = dict(
        resolution=float(rospy.get_param("~resolution", 0.05)),
        max_range=float(rospy.get_param("~max_range", 12.0)),
        obstacle_min_above_m=float(rospy.get_param("~pointcloud_min_z", 0.15)),
        obstacle_max_above_m=float(rospy.get_param("~pointcloud_max_z", 1.5)),
        max_keyframes=int(rospy.get_param("~max_keyframes", 200)),
    )
    interval = max(3.0, float(rospy.get_param("~min_rebuild_interval_s", 15.0)))
    latest_update = [None]
    published_update = None
    revision = 0
    last_attempt = float("-inf")
    listener = tf.TransformListener()
    dump = rospy.ServiceProxy(dump_service, DumpGraph)
    pub = rospy.Publisher(output_topic, OccupancyGrid, latch=True, queue_size=1)

    def on_graph_update(msg):
        latest_update[0] = msg.header.stamp.to_nsec()

    rospy.Subscriber(graph_topic, TransformStamped, on_graph_update, queue_size=1)
    rate = rospy.Rate(2.0)
    while not rospy.is_shutdown():
        update = latest_update[0]
        now = rospy.get_time()
        # Attempt an initial snapshot even if the node starts after the first graph update.
        if (revision == 0 or update != published_update) and now - last_attempt >= interval:
            last_attempt = now
            try:
                listener.waitForTransform("base_link", sensor_frame, rospy.Time(0), rospy.Duration(1.0))
                lidar_in_body, _ = listener.lookupTransform("base_link", sensor_frame, rospy.Time(0))
                origin = lidar_in_body if cloud_frame == "base_link" else (0.0, 0.0, 0.0)
                # The installed LiDAR and base axes are parallel.
                floor_z = -0.371 if cloud_frame == "base_link" else -0.371 - lidar_in_body[2]
                directory = tempfile.mkdtemp(prefix="airace-hdl-graph-", dir="/tmp")
                try:
                    if not dump(directory).success:
                        raise ValueError("HDL graph snapshot failed")
                    builder = KeyframeMapBuilder(floor_z=floor_z, **settings)
                    grid = rebuild_graph_snapshot(directory, builder, origin, revision + 1, cloud_frame)
                finally:
                    shutil.rmtree(directory)
                if grid is not None:
                    revision += 1
                    published_update = update
                    message = OccupancyGrid()
                    message.header = Header(stamp=rospy.Time.now(), frame_id="map")
                    message.info = MapMetaData()
                    message.info.resolution = float(grid.resolution)
                    message.info.width = int(grid.width)
                    message.info.height = int(grid.height)
                    message.info.origin = Pose(
                        position=Point(grid.origin_xy[0], grid.origin_xy[1], 0.0),
                        orientation=Quaternion(*yaw_to_quaternion(0.0)),
                    )
                    message.data = grid.to_occupancy_int8()
                    pub.publish(message)
                    rospy.loginfo("HDL occupancy snapshot published rev=%d (%dx%d)",
                                  revision, grid.width, grid.height)
            except (tf.Exception, rospy.ServiceException, IOError, ValueError, KeyError) as error:
                rospy.logwarn_throttle(15.0, "HDL occupancy snapshot unavailable: %s", error)
        rate.sleep()


def main(argv=None):
    import rospy

    parser = argparse.ArgumentParser(description=__doc__)
    args = sys.argv if argv is None else [sys.argv[0]] + list(argv)
    parser.parse_args(rospy.myargv(argv=args)[1:])
    run_ros_node()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
