"""Synthetic cross-platform parity probes for the original shared navigation code.

No ROS, SDK, actuator or MuJoCo process is imported. Run this identical source
on Windows and Xavier, then compare rounded decision fingerprints and raw data.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import platform
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from host_ui.app.config import Config
from host_ui.app.explore import create_exploration_planner
from host_ui.app.nav import PointNavigator
from host_ui.app.types import GridMap


def fixture(name):
    width, height, resolution = 80, 60, .1
    yaw = 33. if name == "rotated_origin" else 0.
    grid = GridMap(width, height, resolution, (-4., -3., yaw), data=bytes(width * height), name="map")
    if name == "detour":
        for y in range(17, 44):
            grid.data[y * width + 40] = 100
    if name == "unknown_barrier":
        for y in range(height):
            for x in range(38, 44):
                grid.data[y * width + x] = 255
    if name in ("detour", "rotated_origin"):
        # A real unknown boundary supplies Frontier candidates in these fixtures.
        for y in range(height):
            for x in range(73, width):
                grid.data[y * width + x] = 255
    start, goal = grid.cell_center(15, 30), grid.cell_center(65, 30)
    # Host adapter poses use yaw in degrees.
    pose = (start[0], start[1], yaw)
    return grid, pose, goal


def rounded(value):
    if isinstance(value, float):
        return round(value, 9) if math.isfinite(value) else str(value)
    if isinstance(value, dict):
        return {key: rounded(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [rounded(item) for item in value]
    return value


def evaluate(config):
    nav_config = dict(config.get("nav"))
    nav_config["shared_exploration_core_enabled"] = config.get("explore.shared_core_enabled", False)
    nav_config["exploration_controller"] = config.get("explore.exploration_controller", "legacy")
    explore_config = dict(config.get("explore"))
    explore_config["inflate_m"] = nav_config["inflate_m"]
    explore_config["arrival_tolerance_m"] = nav_config["tolerance_m"]
    cases = []
    for name in ("open", "detour", "unknown_barrier", "rotated_origin"):
        grid, pose, goal = fixture(name)
        navigator = PointNavigator(nav_config, config.get("limits"))
        ok, message = navigator.set_goal(goal[0], goal[1], None, grid, pose, 100.)
        path = list(navigator.snapshot().path)
        commands = []
        if ok:
            for now in (100.04, 100.08, 100.12):
                commands.append(navigator.update(now, pose, grid, linear_speed_m_s=0.))
        explorer = create_exploration_planner(explore_config)
        exploration_goal = explorer.next_goal(grid, pose, 100.)
        cases.append(dict(name=name, input_grid_sha256=hashlib.sha256(bytes(grid.data)).hexdigest(),
            pose=pose, requested_goal=goal, planning_ok=ok, planning_message=message,
            path=path, commands=commands, exploration_goal=exploration_goal, exploration_stats=explorer.stats()))
    result = dict(schema="lite2-p6-synthetic-parity-v1", synthetic=True,
                  algorithm_parameters=dict(nav=nav_config, explore=explore_config, limits=config.get("limits")),
                  cases=rounded(cases))
    result["decision_fingerprint"] = hashlib.sha256(json.dumps(result, ensure_ascii=False,
        sort_keys=True, allow_nan=False, separators=(",", ":")).encode("utf-8")).hexdigest()
    result["environment"] = dict(python=sys.version, platform=platform.platform(), machine=platform.machine())
    result["source_sha256"] = {relative: hashlib.sha256((ROOT / relative).read_bytes()).hexdigest()
        for relative in ("host_ui/app/nav.py", "host_ui/app/explore.py",
                         "lite2_sim/controllers/sensor_capture/navigation_core/pure_pursuit.py",
                         "lite2_sim/controllers/sensor_capture/navigation_core/planner.py",
                         "lite2_sim/controllers/sensor_capture/navigation_core/sim_frontier_port.py")}
    result["motion_output_enabled"] = False
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", required=True)
    parser.add_argument("--config")
    args = parser.parse_args()
    data = {"explore": {"exploration_controller": "sim_ported"}, "map": {"demo": False}}
    if args.config:
        data = json.loads(Path(args.config).read_text(encoding="utf-8"))
        data = data.get("config", data)
    result = evaluate(Config(data))
    target = Path(args.output)
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf-8")
    print(json.dumps(dict(output=str(target), fingerprint=result["decision_fingerprint"],
                          cases=len(result["cases"]), synthetic=True)))


if __name__ == "__main__":
    main()
