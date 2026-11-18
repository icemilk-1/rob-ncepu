"""Diagnose a saved navigation map without connecting to or commanding a robot.

Example (pose is in map coordinates, yaw in degrees)::

    python host_ui/tools/diagnose_navigation_map.py saved/map.json \
        --pose 0.0 0.0 0.0 --inflate-m 0.30 --out report.json

The blocked mask is exactly the navigator's mask with unknown cells forbidden.
Distances describe the saved grid, not measured clearance or obstacle provenance.
"""
from __future__ import annotations

import argparse
from collections import deque
import hashlib
import json
import math
from pathlib import Path
import sys

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from host_ui.app.mapstore import load_map_file
from host_ui.app.nav import _build_blocked
from host_ui.app.types import GridMap, wrap_deg


def _reachable_count(blocked: bytearray, width: int, height: int,
                     start: tuple[int, int]) -> int:
    """Use A*'s eight neighbours and forbid diagonal corner cutting."""
    sx, sy = start
    if not (0 <= sx < width and 0 <= sy < height):
        return 0
    index = sy * width + sx
    if blocked[index]:
        return 0
    seen = bytearray(width * height)
    seen[index] = 1
    queue = deque([index])
    count = 0
    while queue:
        index = queue.popleft()
        count += 1
        x, y = index % width, index // width
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1),
                       (1, 1), (1, -1), (-1, 1), (-1, -1)):
            xx, yy = x + dx, y + dy
            if not (0 <= xx < width and 0 <= yy < height):
                continue
            neighbour = yy * width + xx
            if seen[neighbour] or blocked[neighbour]:
                continue
            if dx and dy and (blocked[y * width + xx] or blocked[yy * width + x]):
                continue
            seen[neighbour] = 1
            queue.append(neighbour)
    return count


def diagnose_grid(grid: GridMap, pose: tuple[float, float, float],
                  inflate_m: float = 0.30) -> dict:
    """Return JSON-compatible diagnostics; never modify ``grid`` or its data."""
    if len(pose) != 3 or not all(math.isfinite(float(value)) for value in pose):
        raise ValueError("pose must contain finite map x, y and yaw_deg")
    inflate_m = float(inflate_m)
    if not math.isfinite(inflate_m) or inflate_m < 0:
        raise ValueError("inflate_m must be finite and nonnegative")
    if not math.isfinite(grid.resolution) or grid.resolution <= 0:
        raise ValueError("map resolution must be finite and positive")
    if not all(math.isfinite(value) for value in grid.origin):
        raise ValueError("map origin must be finite")
    x, y, yaw_deg = (float(value) for value in pose)
    gx, gy = grid.world_to_index(x, y)
    in_bounds = grid.contains_cell(gx, gy)
    blocked, width, height = _build_blocked(grid, inflate_m, False)
    raw_blocked, _, _ = _build_blocked(grid, 0.0, False)
    start_blocked = not in_bounds or bool(blocked[gy * width + gx])
    cell_x, cell_y = grid.world_to_cell(x, y)
    counts = {"free": 0, "occupied": 0, "unknown": 0}
    nearest: dict[str, dict | None] = {"occupied": None, "unknown": None}
    nearest_keys: dict[str, tuple] = {}
    inflation_sources: list[dict] = []
    source_count = 0
    radius_cells = inflate_m / grid.resolution

    for index, raw in enumerate(grid.data):
        value = raw - 256 if raw > 127 else raw
        kind = "unknown" if value < 0 else "occupied" if value >= 50 else "free"
        counts[kind] += 1
        if kind == "free":
            continue
        xx, yy = index % width, index // width
        wx, wy = grid.cell_center(xx, yy)
        dx, dy = wx - x, wy - y
        center_distance = math.hypot(dx, dy)
        # Rotate into grid axes: exact distance from pose to the square cell.
        edge_dx = max(abs(xx + 0.5 - cell_x) - 0.5, 0.0)
        edge_dy = max(abs(yy + 0.5 - cell_y) - 0.5, 0.0)
        edge_distance = math.hypot(edge_dx, edge_dy) * grid.resolution
        bearing = math.degrees(math.atan2(dy, dx)) if center_distance else None
        item = {
            "cell": [xx, yy], "value": value, "kind": kind,
            "world_center_m": [wx, wy],
            "center_distance_m": center_distance,
            "cell_edge_distance_m": edge_distance,
            "bearing_map_deg": bearing,
            "bearing_body_deg": wrap_deg(bearing - yaw_deg) if bearing is not None else None,
        }
        key = (edge_distance, center_distance, index)
        if kind not in nearest_keys or key < nearest_keys[kind]:
            nearest_keys[kind] = key
            nearest[kind] = item
        # Match the navigator's centre-to-centre Euclidean inflation exactly.
        if in_bounds and (xx - gx) ** 2 + (yy - gy) ** 2 <= radius_cells ** 2 + 1e-9:
            source_count += 1
            inflation_sources.append(item)
            # A large user-supplied inflation must not retain every source cell.
            inflation_sources.sort(key=lambda source: (source["center_distance_m"], source["cell"]))
            del inflation_sources[12:]

    inflation_sources.sort(key=lambda item: (item["center_distance_m"], item["cell"]))
    reachable = _reachable_count(blocked, width, height, (gx, gy))
    traversable = len(blocked) - sum(blocked)
    raw_reachable = _reachable_count(raw_blocked, width, height, (gx, gy))
    if not in_bounds:
        reason = "start_outside_map"
    elif grid.at(gx, gy) < 0:
        reason = "start_unknown"
    elif grid.at(gx, gy) >= 50:
        reason = "start_occupied"
    elif start_blocked:
        reason = "start_in_inflation"
    else:
        reason = "start_traversable"

    return {
        "schema": "lite2-navigation-map-diagnostic-v1",
        "map": {**grid.describe(), "row_order": "bottom", "cells": grid.cells,
                "cell_counts": counts,
                "grid_data_sha256": hashlib.sha256(grid.data).hexdigest()},
        "pose": {"x": x, "y": y, "yaw_deg": yaw_deg, "frame": "map",
                 "source": "caller_supplied", "observation_stamp": None},
        "planning": {"inflate_m": inflate_m, "allow_unknown": False,
                     "diagonal_corner_cutting": False, "self_clearing": False},
        "start": {"cell": [gx, gy], "in_bounds": in_bounds,
                  "raw_value": grid.at(gx, gy) if in_bounds else None,
                  "blocked": start_blocked, "reason": reason,
                  "map_edge_distance_m": min(cell_x, cell_y, width - cell_x,
                                             height - cell_y) * grid.resolution if in_bounds else None,
                  "inflation_source_count": source_count,
                  "inflation_sources_preview": inflation_sources[:12]},
        "nearest": nearest,
        "connectivity": {
            "reachable_known_free_cells": reachable,
            "reachable_known_free_area_m2": reachable * grid.resolution ** 2,
            "traversable_known_free_cells": traversable,
            "unreachable_traversable_cells": traversable - reachable,
            "raw_known_free_component_cells": raw_reachable,
        },
        "limitations": [
            "Saved-map diagnosis only; source timestamps, TF history, point heights and obstacle provenance are unavailable.",
            "Distances refer to grid cells and robot centre, not a measured robot footprint or live obstacle clearance.",
            "A traversable start does not establish localization quality or permission to move.",
        ],
    }


def diagnose_file(path: str | Path, pose: tuple[float, float, float],
                  inflate_m: float = 0.30) -> dict:
    source = Path(path).resolve()
    grid = load_map_file(source)
    report = diagnose_grid(grid, pose, inflate_m)
    report["source"] = {"path": str(source),
                        "file_sha256": hashlib.sha256(source.read_bytes()).hexdigest()}
    return report


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("map_file", type=Path)
    parser.add_argument("--pose", type=float, nargs=3, metavar=("X", "Y", "YAW_DEG"), required=True)
    parser.add_argument("--inflate-m", type=float, default=0.30)
    parser.add_argument("--out", type=Path, help="Optional JSON report; must differ from the source map")
    args = parser.parse_args(argv)
    try:
        if args.out is not None:
            if (args.out.resolve() == args.map_file.resolve()
                    or (args.out.exists() and args.map_file.exists()
                        and args.out.samefile(args.map_file))):
                raise ValueError("output must not overwrite the source map")
            if args.out.suffix.lower() != ".json":
                raise ValueError("output report must have a .json extension")
        report = diagnose_file(args.map_file, tuple(args.pose), args.inflate_m)
        rendered = json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False)
        if args.out is not None:
            args.out.parent.mkdir(parents=True, exist_ok=True)
            args.out.write_text(rendered + "\n", encoding="utf-8")
        print(rendered)
        return 0
    except (OSError, ValueError, TypeError, OverflowError) as error:
        print(json.dumps({"error": str(error)}, ensure_ascii=False), file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
