"""Rebuild a 2-D occupancy grid from optimized keyframe clouds with ray casting.

Stores keyframes as {id, stamp, cloud_frame, sensor_origin, cloud, optimized_pose,
revision}. After loop closure, re-insert every keyframe from its optimized sensor
origin so free, occupied and unknown cells stay consistent with the pose graph.

This is an offline/onboard-library implementation. It does not talk to ROS by
itself. Publishing /projected_map remains the caller's responsibility.
"""
from __future__ import annotations

import hashlib
import math
from dataclasses import dataclass, field
from typing import Iterable, Sequence


Point = tuple[float, float, float]
Pose2D = tuple[float, float, float]  # x, y, yaw_rad


def _finite(value: float) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def _transform_point(pose: Pose2D, point: Point) -> tuple[float, float]:
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return x + c * point[0] - s * point[1], y + s * point[0] + c * point[1]


@dataclass
class Keyframe:
    keyframe_id: int
    stamp: float
    cloud_frame: str
    sensor_origin: Point
    cloud: list[Point]
    optimized_pose: Pose2D
    revision: int = 0


@dataclass
class OccupancyGrid2D:
    width: int
    height: int
    resolution: float
    origin_xy: tuple[float, float]
    # 0 unknown, 1 free, 2 occupied (compact rebuild buffer before ROS mapping)
    cells: bytearray = field(default_factory=bytearray)
    content_revision: int = 0
    map_identity: str = ""

    def __post_init__(self) -> None:
        expected = self.width * self.height
        if len(self.cells) != expected:
            self.cells = bytearray(expected)  # unknown
        if not self.map_identity:
            self.map_identity = "unassigned"

    def index(self, x: float, y: float) -> tuple[int, int] | None:
        gx = int(math.floor((x - self.origin_xy[0]) / self.resolution))
        gy = int(math.floor((y - self.origin_xy[1]) / self.resolution))
        if 0 <= gx < self.width and 0 <= gy < self.height:
            return gx, gy
        return None

    def set_cell(self, gx: int, gy: int, value: int) -> None:
        self.cells[gy * self.width + gx] = value & 0xFF

    def get_cell(self, gx: int, gy: int) -> int:
        return self.cells[gy * self.width + gx]

    def to_occupancy_int8(self) -> list[int]:
        """Map rebuild buffer to ROS OccupancyGrid int8 semantics."""
        out = []
        for value in self.cells:
            if value == 2:
                out.append(100)
            elif value == 1:
                out.append(0)
            else:
                out.append(-1)
        return out


class KeyframeMapBuilder:
    """Accumulate optimized keyframes and rebuild the whole grid atomically."""

    def __init__(
        self,
        resolution: float = 0.05,
        max_range: float = 12.0,
        obstacle_min_above_m: float = 0.05,
        obstacle_max_above_m: float = 1.5,
        floor_z: float = 0.0,
    ) -> None:
        if not (_finite(resolution) and resolution > 0):
            raise ValueError("resolution must be positive")
        if not (_finite(max_range) and max_range > 0):
            raise ValueError("max_range must be positive")
        self.resolution = float(resolution)
        self.max_range = float(max_range)
        self.obstacle_min_above_m = float(obstacle_min_above_m)
        self.obstacle_max_above_m = float(obstacle_max_above_m)
        self.floor_z = float(floor_z)
        self._keyframes: dict[int, Keyframe] = {}
        self._revision = 0
        self._published: OccupancyGrid2D | None = None

    @property
    def revision(self) -> int:
        return self._revision

    def upsert(self, keyframe: Keyframe) -> None:
        if not isinstance(keyframe, Keyframe):
            raise TypeError("keyframe")
        if keyframe.keyframe_id < 0:
            raise ValueError("keyframe_id")
        self._keyframes[int(keyframe.keyframe_id)] = keyframe

    def update_pose(self, keyframe_id: int, optimized_pose: Pose2D, revision: int) -> None:
        item = self._keyframes.get(int(keyframe_id))
        if item is None:
            raise KeyError(keyframe_id)
        if len(optimized_pose) != 3 or not all(_finite(v) for v in optimized_pose):
            raise ValueError("optimized_pose")
        item.optimized_pose = (float(optimized_pose[0]), float(optimized_pose[1]),
                               float(optimized_pose[2]))
        item.revision = int(revision)

    def _bounds(self) -> tuple[float, float, float, float]:
        xs: list[float] = []
        ys: list[float] = []
        for keyframe in self._keyframes.values():
            ox, oy = _transform_point(keyframe.optimized_pose, keyframe.sensor_origin)
            xs.append(ox)
            ys.append(oy)
            for point in keyframe.cloud:
                height = point[2] - self.floor_z
                if height < self.obstacle_min_above_m or height > self.obstacle_max_above_m:
                    continue
                wx, wy = _transform_point(keyframe.optimized_pose, point)
                if math.hypot(wx - ox, wy - oy) > self.max_range:
                    continue
                xs.append(wx)
                ys.append(wy)
        if not xs:
            return -1.0, -1.0, 1.0, 1.0
        pad = self.resolution * 2
        return min(xs) - pad, min(ys) - pad, max(xs) + pad, max(ys) + pad

    def _mark_ray(self, grid: OccupancyGrid2D, x0: float, y0: float,
                  x1: float, y1: float, hit: bool) -> None:
        start = grid.index(x0, y0)
        end = grid.index(x1, y1)
        if start is None or end is None:
            return
        x, y = start
        x_end, y_end = end
        dx = abs(x_end - x)
        dy = -abs(y_end - y)
        sx = 1 if x < x_end else -1
        sy = 1 if y < y_end else -1
        err = dx + dy
        while True:
            if (x, y) == (x_end, y_end):
                if hit:
                    grid.set_cell(x, y, 2)
                elif grid.get_cell(x, y) != 2:
                    grid.set_cell(x, y, 1)
                break
            if grid.get_cell(x, y) != 2:
                grid.set_cell(x, y, 1)
            e2 = 2 * err
            if e2 >= dy:
                err += dy
                x += sx
            if e2 <= dx:
                err += dx
                y += sy

    def rebuild(self) -> OccupancyGrid2D:
        min_x, min_y, max_x, max_y = self._bounds()
        width = max(1, int(math.ceil((max_x - min_x) / self.resolution)))
        height = max(1, int(math.ceil((max_y - min_y) / self.resolution)))
        # Cap pathological sizes for unit tests / small rooms.
        if width * height > 4_000_000:
            raise ValueError("rebuild grid too large")
        grid = OccupancyGrid2D(width, height, self.resolution, (min_x, min_y))
        for keyframe in sorted(self._keyframes.values(), key=lambda item: item.keyframe_id):
            ox, oy = _transform_point(keyframe.optimized_pose, keyframe.sensor_origin)
            for point in keyframe.cloud:
                height = point[2] - self.floor_z
                if height < self.obstacle_min_above_m or height > self.obstacle_max_above_m:
                    continue
                wx, wy = _transform_point(keyframe.optimized_pose, point)
                distance = math.hypot(wx - ox, wy - oy)
                if distance < 1e-6 or distance > self.max_range:
                    continue
                self._mark_ray(grid, ox, oy, wx, wy, hit=True)
        self._revision += 1
        digest = hashlib.sha256(bytes(grid.cells)).hexdigest()[:16]
        grid.content_revision = self._revision
        grid.map_identity = f"kf-rebuild-{self._revision}-{digest}"
        self._published = grid
        return grid

    def published(self) -> OccupancyGrid2D | None:
        return self._published

    def export_keyframes(self) -> list[dict]:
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
    def from_export(cls, rows: Iterable[dict], **kwargs) -> "KeyframeMapBuilder":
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
