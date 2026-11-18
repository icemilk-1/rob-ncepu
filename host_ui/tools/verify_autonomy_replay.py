"""Deterministic, hardware-free exploration and navigation acceptance.

Run from any directory::

    python host_ui/tools/verify_autonomy_replay.py --out docs/acceptance/autonomy_replay.json

The real frontier selector and point navigator drive a kinematic robot. A simulated
occluding 360-degree lidar reveals an initially unknown two-room map. Ground truth
is used only by the simulated sensor and an independent trajectory audit. This is
software evidence, not a SLAM accuracy, physical stopping, or real-robot test.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from host_ui.app.explore import ExplorationPlanner
from host_ui.app.nav import PointNavigator
from host_ui.app.types import GridMap, wrap_deg


def build_scene() -> tuple[GridMap, tuple[float, float, float]]:
    """Two rooms, a 1.3 m doorway, and obstacles away from that doorway."""
    width, height = 72, 48
    truth = GridMap(width, height, 0.1, data=bytes(width * height),
                    name="two_rooms_doorway_obstacles")
    for x in range(width):
        truth.set(x, 0, 100)
        truth.set(x, height - 1, 100)
    for y in range(height):
        truth.set(0, y, 100)
        truth.set(width - 1, y, 100)
        if not 18 <= y <= 30:
            truth.set(35, y, 100)
    for left, bottom, right, top in ((15, 9, 20, 13), (53, 31, 58, 36)):
        for y in range(bottom, top + 1):
            for x in range(left, right + 1):
                truth.set(x, y, 100)
    return truth, (1.25, 2.45, 0.0)


def reveal_scan(truth: GridMap, observed: GridMap,
                pose: tuple[float, float, float], sensor_range_m: float = 2.0,
                rays: int = 360) -> int:
    """Reveal free cells and the first hit; opaque walls hide cells behind them."""
    before = observed.data.count(255)
    step = truth.resolution * 0.4
    for ray in range(rays):
        angle = 2 * math.pi * ray / rays
        dx, dy = math.cos(angle), math.sin(angle)
        previous = None
        for sample in range(int(math.ceil(sensor_range_m / step)) + 1):
            distance = min(sensor_range_m, sample * step)
            cell = truth.world_to_index(pose[0] + distance * dx,
                                       pose[1] + distance * dy)
            if cell == previous:
                continue
            previous = cell
            if not truth.contains_cell(*cell):
                break
            value = truth.at(*cell)
            observed.set(*cell, value)
            if value >= 50:
                break
    return before - observed.data.count(255)


def integrate(pose: tuple[float, float, float], command: tuple[float, float],
              dt: float) -> tuple[float, float, float]:
    linear, angular = command
    x, y, yaw_deg = pose
    yaw = math.radians(yaw_deg)
    if abs(angular) > 1e-10:
        x += linear / angular * (math.sin(yaw + angular * dt) - math.sin(yaw))
        y -= linear / angular * (math.cos(yaw + angular * dt) - math.cos(yaw))
    else:
        x += linear * dt * math.cos(yaw)
        y += linear * dt * math.sin(yaw)
    return x, y, wrap_deg(yaw_deg + math.degrees(angular * dt))


def truth_clearance_mask(truth: GridMap, inflation_m: float) -> bytearray:
    """Brute-force truth inflation, independent of the production distance transform."""
    blocked = bytearray(truth.cells)
    radius = inflation_m / truth.resolution
    pad = math.ceil(radius)
    offsets = [(dx, dy) for dy in range(-pad, pad + 1)
               for dx in range(-pad, pad + 1)
               if dx * dx + dy * dy <= radius * radius + 1e-9]
    for y in range(truth.height):
        for x in range(truth.width):
            if truth.at(x, y) < 50:
                continue
            for dx, dy in offsets:
                nx, ny = x + dx, y + dy
                if truth.contains_cell(nx, ny):
                    blocked[ny * truth.width + nx] = 1
    return blocked


def truth_segment_clear(truth: GridMap, blocked: bytearray,
                        start: tuple[float, float], end: tuple[float, float]) -> bool:
    """Audit each segment against closed blocked cell boxes (Liang--Barsky clipping).

    This checker deliberately does not call the production path collision checker.
    The synthetic scene has zero map rotation and origin; the audit uses that fact.
    """
    ax, ay = truth.world_to_cell(*start)
    bx, by = truth.world_to_cell(*end)
    if not (0 <= ax < truth.width and 0 <= bx < truth.width
            and 0 <= ay < truth.height and 0 <= by < truth.height):
        return False
    for y in range(math.floor(min(ay, by)), math.floor(max(ay, by)) + 1):
        for x in range(math.floor(min(ax, bx)), math.floor(max(ax, bx)) + 1):
            if not blocked[y * truth.width + x]:
                continue
            lower, upper = 0.0, 1.0
            for point, delta, minimum, maximum in (
                    (ax, bx - ax, x, x + 1), (ay, by - ay, y, y + 1)):
                if abs(delta) < 1e-12:
                    if not minimum <= point <= maximum:
                        lower, upper = 1.0, 0.0
                        break
                else:
                    enter, leave = (minimum - point) / delta, (maximum - point) / delta
                    lower = max(lower, min(enter, leave))
                    upper = min(upper, max(enter, leave))
            if lower <= upper:
                return False
    return True


def run_replay(*, max_steps: int = 6000, dt: float = 0.1,
               sensor_range_m: float = 2.0) -> dict:
    if max_steps <= 0 or not math.isfinite(dt) or not 0 < dt <= 0.2:
        raise ValueError("max_steps must be positive and dt must be in (0, 0.2]")
    if not math.isfinite(sensor_range_m) or sensor_range_m < 0.5:
        raise ValueError("sensor_range_m must be finite and at least 0.5")
    truth, pose = build_scene()
    observed = GridMap(truth.width, truth.height, truth.resolution,
                       truth.origin, name=truth.name)
    inflation = 0.25
    selector = ExplorationPlanner({"min_frontier_cells": 3,
                                  "max_goal_distance_m": 20.0,
                                  "gain_weight": 0.15,
                                  "inflate_m": inflation,
                                  "max_backoff_m": 0.65,
                                  "blacklist_radius_m": 0.2})
    navigator = PointNavigator({"inflate_m": inflation,
                                "allow_unknown": False,
                                "max_speed_m_s": 0.35,
                                "max_yaw_rad_s": 0.9,
                                "lookahead_m": 0.3,
                                "tolerance_m": 0.08,
                                "stuck_timeout_s": 10.0},
                               {"max_forward_m_s": 0.35,
                                "max_yaw_rad_s": 0.9})
    # Separate truth map audit: the planner never receives this map.
    truth_blocked = truth_clearance_mask(truth, inflation)
    reveal_scan(truth, observed, pose, sensor_range_m)
    initial_known = observed.cells - observed.data.count(255)
    initial_free = observed.data.count(0)
    path = [[round(v, 4) for v in pose]]
    goals: list[dict] = []
    motion_distance = 0.0
    collisions = 0
    motion_commands = 0
    right_room_reached = False
    active_goal = None
    final_reason = "step_limit"
    final_command = (0.0, 0.0)
    last_scan_pose = pose
    steps = 0
    for steps in range(1, max_steps + 1):
        now = steps * dt
        if math.dist(pose[:2], last_scan_pose[:2]) >= truth.resolution * 0.7:
            reveal_scan(truth, observed, pose, sensor_range_m)
            last_scan_pose = pose
        if not navigator.snapshot().active:
            if active_goal is not None:
                goals[-1]["result"] = navigator.state
                goals[-1]["finish_message"] = navigator.snapshot().message
                goals[-1]["finished_s"] = round(now, 3)
                if navigator.state == "arrived":
                    reveal_scan(truth, observed, pose, sensor_range_m)
                    selector.mark_visited(*active_goal, observed)
                else:
                    selector.blacklist(*active_goal, navigator.snapshot().message)
                active_goal = None
            goal = selector.next_goal(observed, pose, now)
            if goal is None:
                final_reason = selector.stats()["decision_reason"]
                break
            ok, message = navigator.set_goal(*goal, None, observed, pose, now)
            goals.append({"target": [round(v, 4) for v in goal],
                          "started_s": round(now, 3),
                          "known_cells": observed.cells - observed.data.count(255),
                          "plan_ok": ok, "plan_message": message})
            if not ok:
                goals[-1]["result"] = "planning_failed"
                selector.blacklist(*goal, message)
                if sum(g.get("result") == "planning_failed" for g in goals) >= 3:
                    final_reason = "planning_failures"
                    break
                continue
            active_goal = goal
        command = navigator.update(now, pose, observed) or (0.0, 0.0)
        if any(not math.isfinite(v) for v in command):
            final_reason = "invalid_command"
            break
        if command != (0.0, 0.0):
            motion_commands += 1
        updated_pose = integrate(pose, command, dt)
        # Audit a curved command in small time increments, not just its end point.
        safe = True
        previous = pose[:2]
        for substep in range(1, 5):
            point = integrate(pose, command, dt * substep / 4)[:2]
            if not truth_segment_clear(truth, truth_blocked, previous, point):
                safe = False
                break
            previous = point
        if not safe:
            collisions += 1
            final_reason = "truth_collision"
            break
        motion_distance += math.dist(pose[:2], updated_pose[:2])
        pose = updated_pose
        right_room_reached |= pose[0] > 4.0
        final_command = command
        if steps % 10 == 0:
            path.append([round(v, 4) for v in pose])
    # Explicit cancellation must leave the navigator inactive with no command.
    if active_goal is not None:
        goals[-1]["result"] = "replay_cancelled"
        goals[-1]["finish_message"] = final_reason
        goals[-1]["finished_s"] = round(steps * dt, 3)
    navigator.cancel("offline replay ended")
    final_command = navigator.update((steps + 1) * dt, pose, observed) or (0.0, 0.0)
    known = observed.cells - observed.data.count(255)
    free_total = truth.data.count(0)
    known_free = observed.data.count(0)
    arrived = sum(g.get("result") == "arrived" for g in goals)
    checks = {
        "no_truth_collision": collisions == 0,
        "map_grew": known > initial_known,
        "traveled": motion_distance >= 2.0,
        "multiple_goals_arrived": arrived >= 3,
        "crossed_doorway": right_room_reached,
        "free_space_coverage": known_free / free_total >= 0.85,
        "bounded_termination": final_reason in ("no_frontiers", "no_candidates",
                                                "waiting_for_map", "no_reachable_frontiers"),
        "stopped": not navigator.snapshot().active and final_command == (0.0, 0.0),
    }
    return {
        "schema": "lite2-autonomy-replay-v1",
        "evidence_scope": "software_simulation",
        "real_robot_validated": False,
        "ok": all(checks.values()),
        "checks": checks,
        "scene": {"name": truth.name, "width": truth.width,
                  "height": truth.height, "resolution_m": truth.resolution,
                  "sensor_range_m": sensor_range_m, "inflation_m": inflation,
                  "sensor": "360-degree occluding rays, perfect occupancy",
                  "motion_model": "ideal unicycle, exact pose, no latency"},
        "terminal_state": "completed" if final_reason == "no_frontiers" else "limited",
        "termination_reason": final_reason,
        "simulated_seconds": round(steps * dt, 3),
        "steps": steps,
        "initial_known_cells": initial_known,
        "known_cells": known,
        "initial_known_free_cells": initial_free,
        "known_free_cells": known_free,
        "truth_free_cells": free_total,
        "free_space_coverage": round(known_free / free_total, 4),
        "distance_m": round(motion_distance, 4),
        "motion_commands": motion_commands,
        "collision_count": collisions,
        "goals_arrived": arrived,
        "goals": goals,
        "final_pose": [round(v, 4) for v in pose],
        "final_command": list(final_command),
        "planner_stats": selector.stats(),
        "trajectory_1hz": path,
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path)
    parser.add_argument("--max-steps", type=int, default=6000)
    args = parser.parse_args(argv)
    report = run_replay(max_steps=args.max_steps)
    encoded = json.dumps(report, ensure_ascii=False, indent=2)
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(encoded + "\n", encoding="utf-8")
    print(json.dumps({k: v for k, v in report.items()
                      if k not in ("goals", "trajectory_1hz")}, ensure_ascii=False))
    return 0 if report["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
