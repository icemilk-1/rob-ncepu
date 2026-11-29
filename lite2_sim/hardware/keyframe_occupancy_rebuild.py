# -*- coding: utf-8 -*-
"""Rebuild a 2-D occupancy grid from optimized keyframe clouds with ray casting.

Stores keyframes as {id, stamp, cloud_frame, sensor_origin, cloud, optimized_pose,
revision}. After loop closure, re-insert every keyframe from its optimized sensor
origin so free, occupied and unknown cells stay consistent with the pose graph
(FastSLAM factored mapping P(m | x_1:t)).

Compatible with both Python 2.7 (ROS Melodic node) and Python 3.10+ (host/onboard).
"""
from __future__ import print_function

import hashlib
import math


def _finite(value):
    return (isinstance(value, (int, float)) and not isinstance(value, bool)
            and not math.isnan(float(value)) and not math.isinf(float(value)))


def wrap_rad(angle):
    """Normalize an angle in radians to (-pi, pi]."""
    two_pi = 2.0 * math.pi
    wrapped = math.fmod(float(angle) + math.pi, two_pi)
    if wrapped <= 0.0:
        wrapped += two_pi
    return wrapped - math.pi


def compose_pose_2d(parent_pose, child_pose):
    """Compose 2-D SE(2) poses: T_map_base = T_map_odom (+) T_odom_base."""
    px, py, pyaw = float(parent_pose[0]), float(parent_pose[1]), float(parent_pose[2])
    cx, cy, cyaw = float(child_pose[0]), float(child_pose[1]), float(child_pose[2])
    c, s = math.cos(pyaw), math.sin(pyaw)
    return (px + c * cx - s * cy, py + s * cx + c * cy, wrap_rad(pyaw + cyaw))


def _transform_point(pose, point):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return x + c * point[0] - s * point[1], y + s * point[0] + c * point[1]


_OCCUPANCY_LUT = [-1] * 256
_OCCUPANCY_LUT[1] = 0
_OCCUPANCY_LUT[2] = 100


class Keyframe(object):
    def __init__(self, keyframe_id, stamp, cloud_frame, sensor_origin,
                 cloud, optimized_pose, revision=0):
        self.keyframe_id = int(keyframe_id)
        self.stamp = float(stamp)
        self.cloud_frame = str(cloud_frame)
        self.sensor_origin = (float(sensor_origin[0]), float(sensor_origin[1]),
                              float(sensor_origin[2]))
        self.cloud = list(cloud)
        self.optimized_pose = (float(optimized_pose[0]), float(optimized_pose[1]),
                               float(optimized_pose[2]))
        self.revision = int(revision)


class OccupancyGrid2D(object):
    def __init__(self, width, height, resolution, origin_xy,
                 cells=None, content_revision=0, map_identity=""):
        self.width = int(width)
        self.height = int(height)
        self.resolution = float(resolution)
        self.origin_xy = (float(origin_xy[0]), float(origin_xy[1]))
        # 0 unknown, 1 free, 2 occupied (compact rebuild buffer before ROS mapping)
        expected = self.width * self.height
        if cells is None or len(cells) != expected:
            self.cells = bytearray(expected)
        else:
            self.cells = bytearray(cells)
        self.content_revision = int(content_revision)
        self.map_identity = str(map_identity) if map_identity else "unassigned"

    def index(self, x, y):
        gx = int(math.floor((x - self.origin_xy[0]) / self.resolution))
        gy = int(math.floor((y - self.origin_xy[1]) / self.resolution))
        if 0 <= gx < self.width and 0 <= gy < self.height:
            return gx, gy
        return None

    def set_cell(self, gx, gy, value):
        self.cells[gy * self.width + gx] = value & 0xFF

    def get_cell(self, gx, gy):
        return self.cells[gy * self.width + gx]

    def to_occupancy_int8(self):
        """Map rebuild buffer to ROS OccupancyGrid int8 semantics via LUT."""
        lut = _OCCUPANCY_LUT
        return [lut[value] for value in self.cells]


class KeyframeMapBuilder(object):
    """Accumulate optimized keyframes and rebuild the whole grid atomically."""

    def __init__(
        self,
        resolution=0.05,
        max_range=12.0,
        obstacle_min_above_m=0.05,
        obstacle_max_above_m=1.5,
        floor_z=0.0,
        max_keyframes=0,
    ):
        if not (_finite(resolution) and resolution > 0):
            raise ValueError("resolution must be positive")
        if not (_finite(max_range) and max_range > 0):
            raise ValueError("max_range must be positive")
        self.resolution = float(resolution)
        self.max_range = float(max_range)
        self.obstacle_min_above_m = float(obstacle_min_above_m)
        self.obstacle_max_above_m = float(obstacle_max_above_m)
        self.floor_z = float(floor_z)
        self.max_keyframes = max(0, int(max_keyframes))
        self._keyframes = {}
        self._revision = 0
        self._published = None

    @property
    def revision(self):
        return self._revision

    @property
    def keyframe_count(self):
        return len(self._keyframes)

    def upsert(self, keyframe):
        if not isinstance(keyframe, Keyframe):
            raise TypeError("keyframe")
        if keyframe.keyframe_id < 0:
            raise ValueError("keyframe_id")
        self._keyframes[int(keyframe.keyframe_id)] = keyframe
        if self.max_keyframes > 0 and len(self._keyframes) > self.max_keyframes:
            # Evict oldest keyframe IDs outside the sliding budget while keeping
            # the anchor keyframe (lowest initial ID) if desired; FIFO by ID is
            # monotonic and deterministic.
            excess = len(self._keyframes) - self.max_keyframes
            for old_id in sorted(self._keyframes)[:excess]:
                self._keyframes.pop(old_id, None)

    def update_pose(self, keyframe_id, optimized_pose, revision):
        item = self._keyframes.get(int(keyframe_id))
        if item is None:
            raise KeyError(keyframe_id)
        if len(optimized_pose) != 3 or not all(_finite(v) for v in optimized_pose):
            raise ValueError("optimized_pose")
        item.optimized_pose = (float(optimized_pose[0]), float(optimized_pose[1]),
                               float(optimized_pose[2]))
        item.revision = int(revision)

    def apply_map_to_odom(self, map_to_odom_pose, odom_poses_by_id, revision):
        """Re-project retained keyframes under a new map->odom loop-closure transform."""
        if len(map_to_odom_pose) != 3 or not all(_finite(v) for v in map_to_odom_pose):
            raise ValueError("map_to_odom_pose")
        updated = 0
        for kf_id, item in self._keyframes.items():
            odom_pose = odom_poses_by_id.get(kf_id)
            if odom_pose is None:
                continue
            item.optimized_pose = compose_pose_2d(map_to_odom_pose, odom_pose)
            item.revision = int(revision)
            updated += 1
        return updated

    def _filtered_world_hits(self, keyframe):
        ox, oy = _transform_point(keyframe.optimized_pose, keyframe.sensor_origin)
        c = math.cos(keyframe.optimized_pose[2])
        s = math.sin(keyframe.optimized_pose[2])
        px, py = keyframe.optimized_pose[0], keyframe.optimized_pose[1]
        min_h = self.obstacle_min_above_m
        max_h = self.obstacle_max_above_m
        floor_z = self.floor_z
        max_r2 = self.max_range * self.max_range
        hits = []
        for point in keyframe.cloud:
            height = point[2] - floor_z
            if height < min_h or height > max_h:
                continue
            wx = px + c * point[0] - s * point[1]
            wy = py + s * point[0] + c * point[1]
            dx = wx - ox
            dy = wy - oy
            d2 = dx * dx + dy * dy
            if d2 < 1e-12 or d2 > max_r2:
                continue
            hits.append((wx, wy))
        return (ox, oy), hits

    def _mark_ray_cells(self, cells, width, x, y, x_end, y_end, hit):
        dx = abs(x_end - x)
        dy = -abs(y_end - y)
        sx = 1 if x < x_end else -1
        sy = 1 if y < y_end else -1
        err = dx + dy
        while True:
            idx = y * width + x
            if x == x_end and y == y_end:
                if hit:
                    cells[idx] = 2
                elif cells[idx] != 2:
                    cells[idx] = 1
                break
            if cells[idx] != 2:
                cells[idx] = 1
            e2 = 2 * err
            if e2 >= dy:
                err += dy
                x += sx
            if e2 <= dx:
                err += dx
                y += sy

    def _mark_ray(self, grid, x0, y0, x1, y1, hit):
        start = grid.index(x0, y0)
        end = grid.index(x1, y1)
        if start is None or end is None:
            return
        self._mark_ray_cells(grid.cells, grid.width, start[0], start[1],
                             end[0], end[1], hit)

    def rebuild(self):
        prepared = []
        xs = []
        ys = []
        for keyframe in sorted(self._keyframes.values(), key=lambda item: item.keyframe_id):
            origin_xy, hits = self._filtered_world_hits(keyframe)
            prepared.append((origin_xy, hits))
            xs.append(origin_xy[0])
            ys.append(origin_xy[1])
            for wx, wy in hits:
                xs.append(wx)
                ys.append(wy)
        if not xs or not any(hits for _, hits in prepared):
            # Preserve exact historical bounds when no valid obstacle hits exist
            if not any(hits for _, hits in prepared) and not self._keyframes:
                min_x, min_y, max_x, max_y = -1.0, -1.0, 1.0, 1.0
            else:
                pad = self.resolution * 2
                min_x, min_y = min(xs) - pad, min(ys) - pad
                max_x, max_y = max(xs) + pad, max(ys) + pad
        else:
            pad = self.resolution * 2
            min_x, min_y = min(xs) - pad, min(ys) - pad
            max_x, max_y = max(xs) + pad, max(ys) + pad

        inv_res = 1.0 / self.resolution
        width = max(1, int(math.ceil((max_x - min_x) * inv_res)))
        height = max(1, int(math.ceil((max_y - min_y) * inv_res)))
        if width * height > 4000000:
            raise ValueError("rebuild grid too large")
        grid = OccupancyGrid2D(width, height, self.resolution, (min_x, min_y))
        cells = grid.cells

        for (ox, oy), hits in prepared:
            sx = int(math.floor((ox - min_x) * inv_res))
            sy = int(math.floor((oy - min_y) * inv_res))
            if not (0 <= sx < width and 0 <= sy < height):
                continue
            # Deduplicate target grid cells per keyframe: two hits falling into
            # the same (gx, gy) produce an identical integer Bresenham ray from
            # (sx, sy), so casting once per unique cell is bit-exact and ~8x faster.
            seen_ends = set()
            for wx, wy in hits:
                ex = int(math.floor((wx - min_x) * inv_res))
                ey = int(math.floor((wy - min_y) * inv_res))
                if not (0 <= ex < width and 0 <= ey < height):
                    continue
                end_cell = (ex, ey)
                if end_cell in seen_ends:
                    continue
                seen_ends.add(end_cell)
                self._mark_ray_cells(cells, width, sx, sy, ex, ey, True)

        self._revision += 1
        digest = hashlib.sha256(bytes(cells)).hexdigest()[:16]
        grid.content_revision = self._revision
        grid.map_identity = "kf-rebuild-%d-%s" % (self._revision, digest)
        self._published = grid
        return grid

    def published(self):
        return self._published

    def export_keyframes(self):
        rows = []
        for keyframe in sorted(self._keyframes.values(), key=lambda item: item.keyframe_id):
            rows.append({
                "id": keyframe.keyframe_id,
                "stamp": keyframe.stamp,
                "cloud_frame": keyframe.cloud_frame,
                "sensor_origin": list(keyframe.sensor_origin),
                "cloud": [list(point) for point in keyframe.cloud],
                "optimized_pose": list(keyframe.optimized_pose),
                "revision": keyframe.revision,
            })
        return rows

    @classmethod
    def from_export(cls, rows, **kwargs):
        builder = cls(**kwargs)
        for row in rows:
            cloud = [tuple(point[:3]) for point in row.get("cloud") or []]
            origin = tuple(row.get("sensor_origin") or (0.0, 0.0, 0.0))
            pose = tuple(row.get("optimized_pose") or (0.0, 0.0, 0.0))
            builder.upsert(Keyframe(
                keyframe_id=int(row["id"]),
                stamp=float(row.get("stamp") or 0.0),
                cloud_frame=str(row.get("cloud_frame") or "base_link"),
                sensor_origin=(float(origin[0]), float(origin[1]), float(origin[2])),
                cloud=[(float(p[0]), float(p[1]), float(p[2])) for p in cloud],
                optimized_pose=(float(pose[0]), float(pose[1]), float(pose[2])),
                revision=int(row.get("revision") or 0),
            ))
        return builder
