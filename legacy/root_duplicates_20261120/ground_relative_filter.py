"""Split localization geometry from navigation obstacles by relative height.

Pure Python, no ROS. Points are (x, y, z) in the sensor/cloud frame supplied by
the caller. Floor height is relative to that same frame (typically base_link
after prefiltering), not map Z. Map-frame pointcloud_min_z is not a substitute.
"""
from __future__ import annotations

import math
from typing import Iterable, Sequence


Point = tuple[float, float, float]


def _finite(value: float) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def body_crop_keep(point: Point, box: dict) -> bool:
    """Return True when the point is outside the body box (i.e. keep for mapping)."""
    x, y, z = point
    return not (
        float(box["min_x"]) <= x <= float(box["max_x"])
        and float(box["min_y"]) <= y <= float(box["max_y"])
        and float(box["min_z"]) <= z <= float(box["max_z"])
    )


def relative_height_band(point: Point, floor_z: float,
                         min_above_m: float, max_above_m: float) -> bool:
    height = point[2] - float(floor_z)
    return float(min_above_m) <= height <= float(max_above_m)


DEFAULT_BODY_BOX = {
    "min_x": -0.75,
    "max_x": 0.15,
    "min_y": -0.35,
    "max_y": 0.35,
    "min_z": -1.5,
    "max_z": 0.25,
}


def split_clouds(
    points: Iterable[Sequence[float]],
    *,
    floor_z: float = 0.0,
    obstacle_min_above_m: float = 0.05,
    obstacle_max_above_m: float = 1.5,
    localization_min_above_m: float = -0.2,
    localization_max_above_m: float = 2.0,
    apply_body_crop: bool = True,
    body_box: dict | None = None,
) -> dict:
    """Return localization and obstacle point lists plus rejection counts.

    Localization keeps structural returns (walls/floor edges) with a wider
    vertical band. Obstacle cloud keeps near-ground obstacles after optional
    body crop, using height relative to ``floor_z``.
    """
    if not _finite(floor_z):
        raise ValueError("floor_z must be finite")
    for name, value in (
        ("obstacle_min_above_m", obstacle_min_above_m),
        ("obstacle_max_above_m", obstacle_max_above_m),
        ("localization_min_above_m", localization_min_above_m),
        ("localization_max_above_m", localization_max_above_m),
    ):
        if not _finite(value):
            raise ValueError(f"{name} must be finite")
    if obstacle_max_above_m < obstacle_min_above_m:
        raise ValueError("obstacle height band inverted")
    if localization_max_above_m < localization_min_above_m:
        raise ValueError("localization height band inverted")

    box = dict(body_box or DEFAULT_BODY_BOX)
    localization: list[Point] = []
    obstacles: list[Point] = []
    rejected = {
        "nonfinite": 0,
        "body_crop": 0,
        "below_obstacle_band": 0,
        "above_obstacle_band": 0,
        "outside_localization_band": 0,
    }
    total = 0
    for raw in points:
        if len(raw) < 3:
            rejected["nonfinite"] += 1
            continue
        x, y, z = float(raw[0]), float(raw[1]), float(raw[2])
        if not (_finite(x) and _finite(y) and _finite(z)):
            rejected["nonfinite"] += 1
            continue
        total += 1
        point = (x, y, z)
        if relative_height_band(point, floor_z, localization_min_above_m,
                                localization_max_above_m):
            localization.append(point)
        else:
            rejected["outside_localization_band"] += 1

        if apply_body_crop and not body_crop_keep(point, box):
            rejected["body_crop"] += 1
            continue
        height = z - float(floor_z)
        if height < obstacle_min_above_m:
            rejected["below_obstacle_band"] += 1
            continue
        if height > obstacle_max_above_m:
            rejected["above_obstacle_band"] += 1
            continue
        obstacles.append(point)

    return {
        "schema": "lite2-ground-relative-split-v1",
        "floor_z": float(floor_z),
        "total_input": total,
        "localization_points": localization,
        "obstacle_points": obstacles,
        "rejected": rejected,
        "body_crop_applied": bool(apply_body_crop),
        "notes": [
            "Heights are relative to floor_z in the cloud frame, not map Z.",
            "Publish obstacle_points to octomap; keep localization on /filtered_points.",
        ],
        "real_robot_validated": False,
    }
