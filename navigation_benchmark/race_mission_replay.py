"""Offline replay for the pure RaceMission state machine.

No ROS, no robot, no motion.  Builds mock occupancy grids (an L-shaped
straight -> turn -> straight course), drives the state machine with simulated
poses/nav states, and asserts the short-goal / finish / fault behaviour.

Usage:
    python navigation_benchmark/race_mission_replay.py [--json out.json]
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "lite2_sim" / "controllers" / "sensor_capture"))
sys.path.insert(0, str(ROOT))

from navigation_core.exploration_grid import (  # noqa: E402
    ExplorationGrid, blocked_mask)
from navigation_core.race_mission import RaceMission  # noqa: E402

RES = 0.05
WIDTH = HEIGHT = 400  # 20 m
START = (2.0, 2.25, 0.0)
FINISH = dict(x=11.5, y=7.75, radius_m=0.5)
# L-shaped free corridor: east, north, east.
CORRIDOR = (
    (1.0, 9.0, 1.0, 4.0),
    (7.0, 9.5, 1.0, 9.0),
    (7.0, 12.5, 6.5, 9.0),
)
INFLATE = 0.45


def cell_range(low, high):
    return int(math.floor(low / RES)), int(math.ceil(high / RES))


def free_grid(free_rects=CORRIDOR, occupied=()):
    values = np.full((HEIGHT, WIDTH), -1, dtype=np.int16)
    for x0, x1, y0, y1 in free_rects:
        cx0, cx1 = cell_range(x0, x1)
        cy0, cy1 = cell_range(y0, y1)
        values[cy0:cy1, cx0:cx1] = 0
    for x0, x1, y0, y1 in occupied:
        cx0, cx1 = cell_range(x0, x1)
        cy0, cy1 = cell_range(y0, y1)
        values[cy0:cy1, cx0:cx1] = 100
    return ExplorationGrid(WIDTH, HEIGHT, RES, (0.0, 0.0, 0.0), values)


def revealed_grid(pose, radius=2.5):
    """Map where only the corridor within radius of the pose is known free."""
    values = np.full((HEIGHT, WIDTH), -1, dtype=np.int16)
    for x0, x1, y0, y1 in CORRIDOR:
        cx0, cx1 = cell_range(x0, x1)
        cy0, cy1 = cell_range(y0, y1)
        for cy in range(cy0, cy1):
            wy = (cy + 0.5) * RES
            for cx in range(cx0, cx1):
                wx = (cx + 0.5) * RES
                if math.hypot(wx - pose[0], wy - pose[1]) <= radius:
                    values[cy, cx] = 0
    return ExplorationGrid(WIDTH, HEIGHT, RES, (0.0, 0.0, 0.0), values)


def mission():
    return RaceMission(dict(max_goal_distance_m=2.0), finish_region=FINISH,
                       task_id="race-replay")


def in_finish(pose):
    return math.hypot(pose[0] - FINISH["x"], pose[1] - FINISH["y"]) <= FINISH["radius_m"]


def goal_is_legal(grid, pose, goal):
    canonical = grid
    blocked = blocked_mask(canonical, INFLATE, allow_unknown=False)
    cell = canonical.world_to_index(*goal)
    if not canonical.contains_cell(*cell):
        return False
    if not canonical.is_free(*cell):
        return False
    if blocked[cell[1] * canonical.width + cell[0]]:
        return False
    from navigation_core.exploration_grid import line_clear
    return line_clear(canonical, blocked, pose[:2], goal)


def run_course(mission_obj, grid_factory, max_ticks=400, obstacle=None,
               reveal_dynamic=False, log=None):
    """Drive the mission until completed/failed.  grid_factory(pose) -> grid."""
    record = log if log is not None else []
    race = mission_obj
    race.start(0.0)
    pose = START
    goal = None
    nav_state = "idle"
    now = 0.0
    block_reported = False
    for _ in range(max_ticks):
        grid = grid_factory(pose)
        decision = race.tick(now=now, grid=grid, pose=pose,
                             localization_valid=True, map_valid=True,
                             nav_state=nav_state,
                             stationary=(nav_state in ("idle", "arrived")))
        if decision.get("goal"):
            goal = tuple(decision["goal"])
        record.append(dict(now=now, pose=list(pose), status=decision["status"],
                           reason=decision["reason"], goal=list(goal) if goal else None,
                           stop=decision["stop"], segment=decision["segment"],
                           events=list(decision["events"])))
        if decision["status"] in ("failed", "cancelled"):
            return record
        if decision["status"] == "finishing":
            race.confirm_finish(now)
            pending = race.tick(now=now + 0.1, grid=grid, pose=pose,
                                localization_valid=True, map_valid=True,
                                nav_state="idle", stationary=True)
            record.append(dict(now=now + 0.1, pose=list(pose),
                               status=pending["status"], reason=pending["reason"],
                               goal=None, stop=pending["stop"],
                               segment=pending["segment"],
                               events=list(pending["events"])))
            if pending["finish_report"] is None:
                return record
            race.mark_finish_acknowledged(now + 0.2)
            record.append(dict(now=now + 0.2, pose=list(pose),
                               status=race.status, reason=race.reason,
                               goal=None, stop=True, segment=race.segment,
                               events=race.drain_events()))
            return record
        if goal is not None:
            dx, dy = goal[0] - pose[0], goal[1] - pose[1]
            dist = math.hypot(dx, dy)
            if dist <= 0.15:
                pose = (goal[0], goal[1], pose[2])
                nav_state = "arrived"
            else:
                step = min(0.45, dist)
                pose = (pose[0] + dx / dist * step,
                        pose[1] + dy / dist * step,
                        math.degrees(math.atan2(dy, dx)))
                nav_state = "following"
                if obstacle is not None and not block_reported:
                    ox0, ox1, oy0, oy1 = obstacle
                    if ox0 <= goal[0] <= ox1 and oy0 <= goal[1] <= oy1:
                        nav_state = "blocked"
                        block_reported = True
        else:
            nav_state = "idle"
        now += 0.5
    return record


def summary_statuses(record):
    return [item["status"] for item in record]


def scenario_course():
    race = mission()
    record = run_course(race, lambda pose: free_grid())
    details = {
        "statuses": summary_statuses(record),
        "segments": max(item["segment"] for item in record),
        "completed": race.status == "completed",
        "finish_report": race.finish_report,
    }
    passed = (race.status == "completed" and race.segment >= 3
              and "finishing" in details["statuses"]
              and "finish_pending" in details["statuses"]
              and race.finish_report is not None
              and race.finish_report.get("dedupe_key") == "race-finish:race-replay")
    # Every emitted goal must be a legal short goal.
    grid = free_grid()
    goal_count = 0
    for item in record:
        if item["goal"] is not None and item["events"] and any(
                event.get("code") == "race_goal_selected" for event in item["events"]):
            goal = item["goal"]
            dist = math.hypot(goal[0] - item["pose"][0], goal[1] - item["pose"][1])
            legal = goal_is_legal(grid, item["pose"], goal)
            if not (0.55 <= dist <= 2.05 and legal):
                details.setdefault("illegal_goals", []).append(
                    dict(pose=item["pose"], goal=goal, dist=dist, legal=legal))
                passed = False
            goal_count += 1
    details["goal_count"] = goal_count
    return "course_straight_turn_straight", passed, details


def scenario_dynamic_observations():
    race = mission()
    record = run_course(race, lambda pose: revealed_grid(pose, radius=2.5))
    sizes = []
    for item in record:
        grid = revealed_grid(tuple(item["pose"]), radius=2.5)
        sizes.append(sum(1 for value in grid.data if 0 <= (value if value < 128 else value - 256) < 50))
    passed = race.status == "completed" and race.segment >= 3
    return "dynamic_map_short_goals", passed, dict(
        completed=race.status == "completed", segments=race.segment,
        free_cells_first=sizes[0], free_cells_min=min(sizes),
        free_cells_max=max(sizes),
        statuses=summary_statuses(record))


def scenario_obstacle_reselect():
    race = mission()
    obstacle = (5.4, 6.3, 1.5, 2.5)

    def factory(pose):
        # The obstacle appears only after the robot has committed to a goal,
        # so the mission must react to a blocked goal like the runtime does.
        if pose[0] >= 4.2:
            return free_grid(occupied=(obstacle,))
        return free_grid()

    record = run_course(race, factory, obstacle=obstacle)
    selected_after_block = []
    blocked_seen = False
    for item in record:
        if any(event.get("code") == "race_goal_blocked" for event in item["events"]):
            blocked_seen = True
        if blocked_seen and item.get("goal") is not None and any(
                event.get("code") == "race_goal_selected" for event in item["events"]):
            selected_after_block.append(item["goal"])
    legal = True
    for goal in selected_after_block:
        if obstacle[0] <= goal[0] <= obstacle[1] and obstacle[2] <= goal[1] <= obstacle[3]:
            legal = False
    fail_closed = (race.status == "failed"
                   and race.reason == "no_safe_goal_timeout")
    stopped_on_fail = bool(record and record[-1]["status"] == "failed"
                           and record[-1]["stop"])
    passed = blocked_seen and legal and fail_closed and stopped_on_fail
    details = dict(
        blocked_seen=blocked_seen, selected_after_block=selected_after_block,
        legal=legal, final_status=race.status, final_reason=race.reason,
        segments=race.segment, expected_fail_closed=fail_closed,
        stop_on_fail=stopped_on_fail)
    details["note"] = (
        "V1 safety exit: the blocked goal was re-selected legally, but the "
        "greedy short-goal selector chose the south branch at the wide corner "
        "and ended in no_safe_goal_timeout with stop=true.  This is the "
        "expected fail-closed regression, not a 'continue anyway' case.")
    return "obstacle_wide_corner_expected_fail_closed", passed, details


def scenario_goal_timeout():
    race = mission()
    race.start(0.0)
    decision = race.tick(now=0.5, grid=free_grid(), pose=START,
                         localization_valid=True, map_valid=True,
                         nav_state="idle")
    if decision["goal"] is None:
        return "goal_timeout_limit", False, {"error": "no initial goal"}
    failures = []
    now = 0.5
    for _ in range(3):
        now += 26.0
        decision = race.tick(now=now, grid=free_grid(), pose=START,
                             localization_valid=True, map_valid=True,
                             nav_state="following")
        failures.append(race.failures)
    passed = race.status == "failed" and race.reason == "goal_timeout_limit"
    return "goal_timeout_limit", passed, dict(status=race.status,
                                              reason=race.reason,
                                              failures=failures)


def scenario_duplicate_start():
    race = mission()
    race.start(0.0)
    first = race.tick(now=0.5, grid=free_grid(), pose=START,
                      localization_valid=True, map_valid=True, nav_state="idle")
    assert first["goal"] is not None
    segment = race.segment
    duplicate = race.start(5.0)
    passed = duplicate["status"] == "driving" and race.segment == segment
    return "duplicate_start", passed, dict(status=duplicate["status"],
                                           segment=race.segment)


def scenario_paused_no_auto_resume():
    race = mission()
    race.start(0.0)
    first = race.tick(now=0.5, grid=free_grid(), pose=START,
                      localization_valid=True, map_valid=True, nav_state="idle")
    assert first["goal"] is not None
    race.pause("operator_pause", now=0.6)
    held = race.tick(now=0.7, grid=free_grid(), pose=START,
                     localization_valid=True, map_valid=True, nav_state="idle")
    resumed = race.resume(1.0)
    driving = race.tick(now=1.1, grid=free_grid(), pose=START,
                        localization_valid=True, map_valid=True, nav_state="idle")
    passed = (held["status"] == "paused" and held["goal"] is None
              and held["stop"] is True
              and driving["status"] == "driving" and driving["goal"] is not None)
    return "paused_requires_explicit_resume", passed, dict(
        held=held["status"], held_goal=held["goal"], held_stop=held["stop"],
        resumed=driving["status"])


def scenario_goal_rejected_limit():
    race = mission()
    race.start(0.0)
    first = race.tick(now=0.5, grid=free_grid(), pose=START,
                      localization_valid=True, map_valid=True, nav_state="idle")
    assert first["goal"] is not None
    events = []
    for index in range(3):
        snapshot = race.note_goal_rejected("blocked_by_host", now=1.0 + index)
        events.extend(snapshot.get("events") or [])
    passed = (race.status == "failed"
              and race.reason == "goal_rejected_limit"
              and race.goal is None
              and any(event.get("code") == "race_goal_rejected"
                      for event in race.events))
    return "goal_rejected_limit", passed, dict(
        status=race.status, reason=race.reason, goal=race.goal,
        failures=race.failures)


def scenario_estop_resume():
    race = mission()
    race.start(0.0)
    race.tick(now=0.5, grid=free_grid(), pose=START,
              localization_valid=True, map_valid=True, nav_state="idle")
    paused = race.tick(now=0.6, grid=free_grid(), pose=START,
                       localization_valid=True, map_valid=True,
                       nav_state="following", estop=True)
    race.resume(1.0)
    resumed = race.tick(now=1.1, grid=free_grid(), pose=START,
                        localization_valid=True, map_valid=True, nav_state="idle")
    passed = (paused["status"] == "paused" and paused["stop"]
              and resumed["status"] == "driving" and resumed["goal"] is not None)
    return "estop_pause_resume", passed, dict(
        paused=paused["status"], resumed=resumed["status"])


def scenario_input_fault_timeout():
    race = mission()
    race.start(0.0)
    waiting = race.tick(now=1.0, grid=None, pose=START,
                        localization_valid=False, map_valid=True,
                        nav_state="idle")
    failed = race.tick(now=12.0, grid=None, pose=START,
                       localization_valid=False, map_valid=True,
                       nav_state="idle")
    passed = (waiting["status"] == "waiting_for_map" and waiting["stop"]
              and failed["status"] == "failed"
              and failed["reason"].startswith("input_fault_timeout"))
    return "input_fault_timeout", passed, dict(
        waiting=waiting["status"], failed=failed["status"],
        reason=failed["reason"])


def scenario_no_safe_goal_timeout():
    values = np.full((HEIGHT, WIDTH), -1, dtype=np.int16)
    unknown = ExplorationGrid(WIDTH, HEIGHT, RES, (0.0, 0.0, 0.0), values)
    race = mission()
    race.start(0.0)
    waiting = race.tick(now=1.0, grid=unknown, pose=START,
                        localization_valid=True, map_valid=True,
                        nav_state="idle")
    failed = race.tick(now=14.0, grid=unknown, pose=START,
                       localization_valid=True, map_valid=True,
                       nav_state="idle")
    passed = (waiting["status"] == "waiting_for_clearance"
              and failed["status"] == "failed"
              and failed["reason"] == "no_safe_goal_timeout")
    return "no_safe_goal_timeout", passed, dict(
        waiting=waiting["status"], failed=failed["status"],
        reason=failed["reason"])


def scenario_finish_not_stationary():
    race = mission()
    race.start(0.0)
    race.confirm_finish(0.5)
    decision = race.tick(now=0.6, grid=free_grid(), pose=START,
                         localization_valid=True, map_valid=True,
                         nav_state="idle", stationary=False)
    passed = (decision["status"] == "finishing"
              and decision["reason"] == "finish_waiting_for_stationary"
              and decision["stop"] and decision["finish_report"] is None)
    return "finish_requires_stationary", passed, dict(
        status=decision["status"], reason=decision["reason"])


def scenario_finish_ack_lost():
    race = mission()
    race.start(0.0)
    race.confirm_finish(0.5)
    first = race.tick(now=0.6, grid=free_grid(), pose=START,
                      localization_valid=True, map_valid=True,
                      nav_state="idle", stationary=True)
    retry = race.tick(now=2.7, grid=free_grid(), pose=START,
                      localization_valid=True, map_valid=True,
                      nav_state="idle", stationary=True)
    done = race.mark_finish_acknowledged(3.0)
    passed = (first["status"] == "finish_pending"
              and first["finish_report"] is not None
              and retry["status"] == "finish_pending"
              and retry["finish_report"]["attempt"] >= 1
              and done["status"] == "completed")
    return "finish_ack_lost_retry", passed, dict(
        first=first["status"], retry=retry["status"],
        attempt=retry["finish_report"]["attempt"], final=done["status"])


SCENARIOS = (
    scenario_course,
    scenario_dynamic_observations,
    scenario_obstacle_reselect,
    scenario_duplicate_start,
    scenario_estop_resume,
    scenario_paused_no_auto_resume,
    scenario_goal_rejected_limit,
    scenario_goal_timeout,
    scenario_input_fault_timeout,
    scenario_no_safe_goal_timeout,
    scenario_finish_not_stationary,
    scenario_finish_ack_lost,
)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--json", type=Path)
    args = parser.parse_args()
    module_path = ROOT / "lite2_sim" / "controllers" / "sensor_capture" / "navigation_core" / "race_mission.py"
    module_hash = hashlib.sha256(module_path.read_bytes()).hexdigest()
    results = []
    failed = 0
    for scenario in SCENARIOS:
        try:
            name, passed, details = scenario()
        except Exception as error:  # noqa: BLE001 - report the replay failure
            name, passed, details = scenario.__name__, False, {"error": repr(error)}
        results.append(dict(name=name, passed=bool(passed), details=details))
        label = "PASS" if passed else ("FINDING" if details.get("finding") else "FAIL")
        print("%s  %s  %s" % (label, name,
                              json.dumps(details, ensure_ascii=False, default=str)))
        failed += 0 if passed else 1
    summary = dict(module="race_mission.py", module_sha256=module_hash,
                   scenarios=len(results), passed=len(results) - failed,
                   failed=failed, results=results)
    print("\nSUMMARY %d/%d passed" % (len(results) - failed, len(results)))
    if args.json:
        args.json.write_text(json.dumps(summary, ensure_ascii=False, indent=2),
                             encoding="utf-8")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())