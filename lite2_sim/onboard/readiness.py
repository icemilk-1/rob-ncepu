"""Observable arm/velocity readiness for the onboard console.

This module deliberately does not authorize motion.  The bridge and SafetyCore
remain the authorities; the result is a stable, explainable diagnostic view for
the UI and field evidence.
"""

import time


def _obstacle_state(execution):
    guard = (execution or {}).get("obstacle_guard") or {}
    reason = str(guard.get("reason") or "missing")
    if guard.get("input_error"):
        return "input_error"
    if reason in ("no_observation", "source_missing"):
        return "missing"
    if reason == "stale_observation":
        return "stale"
    if reason == "gate_disabled":
        return "gate_disabled"
    if reason in ("clear", "stopped") and guard.get("calibrated") is True:
        return "ok"
    return reason


def derive(status, mode, *, bridge_armed=False, owns_control=False,
            operator_stale=False, posture_active=False, estop=False):
    """Return separate arm and nonzero-velocity readiness observations.

    Obstacle state is reported for velocity diagnostics only.  It never blocks
    arm readiness or posture transitions, matching the P0 safety contract.
    """
    status = status or {}
    connected = bool(status.get("connected"))
    execution = status.get("execution") or {}
    guard = execution.get("obstacle_guard") or {}
    obstacle = _obstacle_state(execution)
    obstacle_gate_enabled = guard.get("mode") != "diagnostic_only"
    arm_blocking = []
    if mode != "execute":
        arm_blocking.append("shadow_mode")
    if not connected:
        arm_blocking.append("stale_state")
    if estop:
        arm_blocking.append("estop")
    if operator_stale:
        arm_blocking.append("operator_link_timeout")
    arm_allowed = not arm_blocking

    velocity_blocking = list(arm_blocking)
    if posture_active:
        velocity_blocking.append("posture_active")
    if mode == "execute" and not owns_control:
        velocity_blocking.append("control_lease_missing")
    if mode == "execute" and not bridge_armed:
        velocity_blocking.append("execution_not_armed")
    if not status.get("map_health", {}).get("valid"):
        velocity_blocking.append("map_invalid")
    if not status.get("localization", {}).get("valid"):
        velocity_blocking.append("localization_invalid")
    for sensor in ("lidar", "depth"):
        if not (status.get("sensors", {}).get(sensor) or {}).get("valid"):
            velocity_blocking.append("stale_" + sensor)
    if obstacle_gate_enabled and obstacle in ("input_error", "missing", "stale", "no_observation"):
        velocity_blocking.append("obstacle_source_missing" if obstacle == "missing"
                                 else "obstacle_" + obstacle)
    if mode == "execute" and obstacle_gate_enabled and obstacle == "gate_disabled":
        velocity_blocking.append("obstacle_gate_disabled")

    if not connected:
        stage = "BOOT"
    elif not all((status.get("sensors", {}).get(name) or {}).get("valid")
                 for name in ("lidar", "depth")):
        stage = "PERCEPTION_OBSERVED"
    elif not status.get("map_health", {}).get("valid") or not status.get("localization", {}).get("valid"):
        stage = "LOCALIZATION_READY"
    elif not arm_allowed:
        stage = "LOCALIZATION_READY"
    elif not velocity_blocking:
        stage = "MOTION_GUARD_READY"
    else:
        stage = "CONTROL_READY"

    return {
        "observer_only": True,
        "stage": stage,
        "mode": mode,
        "arm_allowed": arm_allowed,
        "velocity_allowed": not velocity_blocking,
        "arm_blocking": arm_blocking,
        "velocity_blocking": velocity_blocking,
        "blocking": {"arm": arm_blocking[0] if arm_blocking else None,
                     "velocity": velocity_blocking[0] if velocity_blocking else None},
        "obstacle_source": obstacle,
        "obstacle_affects": "nonzero_velocity_only" if obstacle_gate_enabled else "diagnostic_only",
        "obstacle_guard": {
            "mode": guard.get("mode") or ("motion_guard" if obstacle == "ok" else "diagnostic_only"),
            "source": obstacle,
            "ready": obstacle == "ok" and guard.get("velocity_guard_ready", True) is not False,
        },
        "at_monotonic_s": time.monotonic(),
    }
