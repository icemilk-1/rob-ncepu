"""One-shot navigation comparison with no transport or motion side effects.

This module constructs private planner, navigator and SafetyCore instances. It
never obtains control authority, updates the live controller, or sends anything.
SafetyCore does not implement the onboard armed/mode or Host operator gates;
those actual snapshot states are reported separately, with unknown states
rejected. Its acceleration result is a fresh single tick, not a replay of the
live controller's output history.
"""
from __future__ import annotations

import copy
import math
import time
from dataclasses import asdict

from .config import DEFAULTS
from .explore import create_exploration_planner
from .nav import PointNavigator
from .state import SafetyCore


def _configuration(config):
    result = copy.deepcopy(DEFAULTS)
    for section, values in dict(config or {}).items():
        if isinstance(values, dict) and isinstance(result.get(section), dict):
            result[section].update(copy.deepcopy(values))
        else:
            result[section] = copy.deepcopy(values)
    return result


def _execution_rejections(runtime, require_operator):
    """Do not turn absent state into an enabled hypothetical robot."""
    reasons = []
    for key, reason in (("link_up", "link_down"), ("armed", "not_armed"),
                        ("mode_confirmed", "mode_not_confirmed")):
        if key not in runtime or runtime[key] is None:
            reasons.append(key + "_unknown")
        elif runtime[key] is not True:
            reasons.append(reason)
    if require_operator and runtime.get("operator_alive") is not True:
        reasons.append("operator_timeout" if runtime.get("operator_alive") is False
                       else "operator_alive_unknown")
    if "estop" not in runtime or runtime["estop"] is None:
        reasons.append("estop_unknown")
    elif runtime["estop"] is not False:
        reasons.append("estop")
    if "posture_action" not in runtime:
        reasons.append("posture_unknown")
    elif runtime["posture_action"]:
        reasons.append("posture")
    return reasons


def evaluate_shadow(grid, pose_deg, config, frame, now, *, runtime_state=None):
    """Evaluate legacy and sim_ported on one unchanged input snapshot.

    ``pose_deg`` is map (x metres, y metres, yaw degrees). ``now`` and Frame.stamp
    use the Host monotonic clock. ``config`` contains the ordinary nav/explore/
    limits/safety sections. ``runtime_state`` must explicitly contain link_up,
    armed, mode_confirmed, operator_alive, estop, posture_action,
    localization_valid, and map_valid; optional source_stamps/ages are preserved.
    Missing validity or control state fails closed. Invalid localization/map
    prevents planning, while a disarmed robot can still have its path inspected.

    Every returned would_send is always zero. would_be_command is a diagnostic
    suggestion after the real snapshot gates, with no associated send operation.
    Instances are intentionally reset for this one-shot comparison, so this does
    not validate goal holding, suppression TTL, or continuous exploration state.
    """
    started = time.perf_counter()
    now = float(now)
    if not math.isfinite(now):
        raise ValueError("shadow timestamp must be finite Host monotonic seconds")
    cfg = _configuration(config)
    runtime = copy.deepcopy(dict(runtime_state or {}))
    frozen_grid = copy.deepcopy(grid)
    frozen_frame = copy.deepcopy(frame)
    try:
        pose = tuple(float(value) for value in pose_deg)
        pose_valid = len(pose) == 3 and all(math.isfinite(value) for value in pose)
    except (TypeError, ValueError):
        pose, pose_valid = None, False

    if frozen_grid is None or runtime.get("map_valid") is not True:
        input_status = "invalid_map"
    elif not pose_valid or runtime.get("localization_valid") is not True:
        input_status = "invalid_localization"
    else:
        input_status = None
    gates = _execution_rejections(runtime, cfg["safety"].get("require_operator", True))
    result = {
        "schema": "lite2-navigation-shadow-v1",
        "timestamp_monotonic_s": now,
        "motion_output_enabled": False,
        "would_send": [0.0, 0.0],
        "scope": "fresh_single_tick_no_stateful_exploration_acceptance",
        "input_status": input_status or "valid",
        "runtime_state": runtime,
        "map": None if frozen_grid is None else {
            "frame_id": frozen_grid.name,
            "source_stamp": frozen_grid.source_stamp,
            "session_id": frozen_grid.session_id,
            "content_revision": frozen_grid.content_revision,
            "map_identity": frozen_grid.map_identity,
            "origin": list(frozen_grid.origin),
            "resolution": frozen_grid.resolution,
            "width": frozen_grid.width,
            "height": frozen_grid.height,
        },
        "pose_map_deg": None if not pose_valid else list(pose),
        "controllers": {},
    }

    for name in ("legacy", "sim_ported"):
        branch_started = time.perf_counter()
        nav_cfg = copy.deepcopy(cfg["nav"])
        explore_cfg = copy.deepcopy(cfg["explore"])
        nav_cfg["exploration_controller"] = name
        explore_cfg["exploration_controller"] = name
        # Do not accidentally compare the older unified_frontier_v1 switch.
        explore_cfg["shared_core_enabled"] = False
        explore_cfg["inflate_m"] = nav_cfg.get("inflate_m", 0.45)
        explore_cfg["allow_unknown"] = nav_cfg.get("allow_unknown", False)
        branch = {
            "controller": name,
            "planning_status": input_status or "not_evaluated",
            "reason": input_status or "",
            "goal": None,
            "path": [],
            "path_frame_id": None if frozen_grid is None else frozen_grid.name,
            "frontiers_preview": [],
            "planner_stats": {},
            "pure_pursuit": None,
            "tracking": {},
            "would_send": [0.0, 0.0],
            "would_be_command": [0.0, 0.0],
        }
        suggestion = None
        try:
            if input_status is None:
                planner = create_exploration_planner(explore_cfg)
                navigator = PointNavigator(nav_cfg, cfg["limits"])
                branch["planner_implementation"] = type(planner).__name__
                # Use the actual navigator's A* start legality; never clear or
                # move the start cell to make a shadow route possible.
                start_ok, reason = navigator.set_goal(
                    pose[0], pose[1], None, frozen_grid, pose, now)
                if not start_ok:
                    branch["planning_status"] = ("start_blocked" if "起点" in reason or "start_blocked" in reason
                                                   else "planning_rejected")
                    branch["reason"] = reason
                else:
                    goal = planner.next_goal(frozen_grid, pose, now)
                    branch["planner_stats"] = copy.deepcopy(planner.stats())
                    branch["frontiers_preview"] = copy.deepcopy(
                        planner.frontiers_preview(frozen_grid, limit=200))[:200]
                    if goal is None:
                        status = branch["planner_stats"].get("decision_reason", "no_candidates")
                        branch["planning_status"] = status
                        branch["reason"] = status
                    else:
                        branch["goal"] = list(goal)
                        ok, reason = navigator.set_goal(
                            goal[0], goal[1], None, frozen_grid, pose, now)
                        branch["reason"] = reason
                        if not ok:
                            branch["planning_status"] = "planning_rejected"
                        else:
                            speed = (None if frozen_frame is None
                                     else frozen_frame.velocity_body[0])
                            suggestion = navigator.update(
                                now, pose, frozen_grid, linear_speed_m_s=speed)
                            snapshot = navigator.snapshot().as_dict()
                            branch["path"] = snapshot["path"]
                            branch["tracking"] = snapshot.get("tracking", {})
                            branch["navigation_state"] = snapshot["state"]
                            branch["planning_status"] = "planned"
                            branch["pure_pursuit"] = (None if suggestion is None
                                                       else list(suggestion))
        except (ValueError, TypeError, IndexError, ArithmeticError) as exc:
            branch["planning_status"] = "error"
            branch["reason"] = str(exc)
            suggestion = None

        safety = SafetyCore(cfg["limits"], cfg["safety"])
        if runtime.get("estop") is True:
            safety.engage_estop("actual snapshot estop")
        if runtime.get("posture_action"):
            safety.begin_posture(runtime["posture_action"], now=now)
        if suggestion is not None:
            safety.set_nav_command(suggestion[0], suggestion[1], active=True)
        decision = safety.tick(now, frozen_frame, runtime.get("link_up") is True)
        branch["safety_core"] = asdict(decision)
        rejected = list(gates)
        if input_status:
            rejected.append(input_status)
        branch["execution_gate"] = {"allowed": not rejected,
                                    "rejections": rejected}
        if (not rejected and branch["planning_status"] == "planned"
                and not decision.zero_reason):
            branch["would_be_command"] = [decision.linear_m_s, decision.angular_rad_s]
        branch["status"] = ("shadow_suggested" if
                            branch["planning_status"] == "planned" and not rejected
                            and not decision.zero_reason else "shadow_rejected")
        branch["compute_time_s"] = time.perf_counter() - branch_started
        result["controllers"][name] = branch
    result["compute_time_s"] = time.perf_counter() - started
    result["status"] = ("shadow_suggested" if any(
        value["status"] == "shadow_suggested" for value in result["controllers"].values())
        else "shadow_rejected")
    return result
