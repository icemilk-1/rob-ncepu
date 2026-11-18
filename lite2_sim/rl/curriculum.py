"""Seeded, bounded task layouts for LiDAR-only navigation curriculum."""

import math


STAGE_ORDER = ("S0", "S1", "S2", "S3", "S4")
STAGE_SPECS = {
    "S0": {"distance_m": [0.4, 0.6], "max_seconds": 25.0, "obstacles": "none"},
    "S1": {"distance_m": [0.6, 1.5], "max_seconds": 40.0, "obstacles": "none"},
    "S2": {"distance_m": [2.0, 3.0], "max_seconds": 70.0, "obstacles": "single_static"},
    "S3": {"distance_m": [5.0, 7.5], "max_seconds": 120.0, "obstacles": "multi_segment_static"},
    "S4": {"distance_m": [2.0, 3.0], "max_seconds": 120.0, "obstacles": "u_turn_recovery"},
}

# Independent validation limits. Passing a stage requires both progress and
# safe behavior; the caller must never promote on training reward alone.
STAGE_GATES = {
    "S0": {"min_success_rate": 0.75, "max_unsafe_proposal_rate": 0.30},
    "S1": {"min_success_rate": 0.60, "max_unsafe_proposal_rate": 0.40},
    "S2": {"min_success_rate": 0.40, "max_unsafe_proposal_rate": 0.45},
    "S3": {"min_success_rate": 0.30, "max_unsafe_proposal_rate": 0.50},
    "S4": {"min_success_rate": 0.30, "max_unsafe_proposal_rate": 0.50},
}


def _uniform(rng, pair):
    return float(rng.uniform(float(pair[0]), float(pair[1])))


def sample_episode(stage, rng):
    """Return a reachable episode layout using only the supplied seeded RNG.

    Obstacle records are ``(name, center_xyz_m)``. Their compiled MuJoCo sizes
    are fixed by the environment; this function only changes their positions.
    """
    if stage not in STAGE_SPECS:
        raise ValueError("Unknown curriculum stage: " + str(stage))
    distance = _uniform(rng, STAGE_SPECS[stage]["distance_m"])
    start_x = float(rng.uniform(-4.65, -4.15))
    start_y = float(rng.uniform(-3.35, -2.65))
    yaw = float(rng.uniform(-0.08, 0.08))
    start = [start_x, start_y]
    obstacles = []
    inactive_x = 30.0

    if stage in ("S0", "S1"):
        angle = float(rng.uniform(-0.16, 0.16)) if stage == "S1" else 0.0
        goal = [start_x + distance * math.cos(angle),
                start_y + distance * math.sin(angle)]
        checkpoints = [goal]
    elif stage == "S2":
        angle = float(rng.uniform(-0.14, 0.14))
        goal = [start_x + distance * math.cos(angle),
                start_y + distance * math.sin(angle)]
        checkpoints = [goal]
        fraction = float(rng.uniform(0.42, 0.60))
        obstacles.append(("curriculum_obstacle_3", [
            start_x + fraction * (goal[0] - start_x),
            start_y + fraction * (goal[1] - start_y), 0.275]))
    elif stage == "S3":
        angle = float(rng.choice([-1.0, 1.0]) * rng.uniform(0.08, 0.22))
        goal = [start_x + distance * math.cos(angle),
                start_y + distance * math.sin(angle)]
        lateral = -1.0 if angle > 0 else 1.0
        checkpoints = [
            [start_x + 0.25 * (goal[0] - start_x) - lateral * 0.65 * math.sin(angle),
             start_y + 0.25 * (goal[1] - start_y) + lateral * 0.65 * math.cos(angle)],
            [start_x + 0.74 * (goal[0] - start_x) + lateral * 0.65 * math.sin(angle),
             start_y + 0.74 * (goal[1] - start_y) - lateral * 0.65 * math.cos(angle)],
            goal,
        ]
        # Two broad, separated gates force a multi-segment path while leaving
        # more than one route around each end inside the 12 x 10 m arena.
        for slot, fraction, offset_sign in ((1, 0.32, 1.0), (2, 0.67, -1.0)):
            fraction += float(rng.uniform(-0.035, 0.035))
            cx = start_x + fraction * (goal[0] - start_x)
            cy = start_y + fraction * (goal[1] - start_y)
            cy += offset_sign * float(rng.uniform(0.05, 0.30))
            obstacles.append(("curriculum_obstacle_%d" % slot, [cx, cy, 0.275]))
        fraction = float(rng.uniform(0.45, 0.58))
        obstacles.append(("curriculum_obstacle_3", [
            start_x + fraction * (goal[0] - start_x),
            start_y + fraction * (goal[1] - start_y), 0.275]))
    else:  # S4: begin inside a passable U, facing its cap; goal is through opening.
        start_x = float(rng.uniform(-2.15, -1.75))
        start_y = float(rng.uniform(-3.15, -2.85))
        yaw = float(rng.uniform(-0.04, 0.04))
        start = [start_x, start_y]
        goal = [start_x - distance, start_y]
        checkpoints = [goal]
        ux, uy = start_x + 0.05, start_y
        obstacles.extend([
            ("curriculum_obstacle_0", [ux + 0.80, uy, 0.275]),
            ("curriculum_obstacle_1", [ux, uy - 0.72, 0.275]),
            ("curriculum_obstacle_2", [ux, uy + 0.72, 0.275]),
        ])

    for slot in range(4):
        name = "curriculum_obstacle_%d" % slot
        if not any(item[0] == name for item in obstacles):
            obstacles.append((name, [inactive_x + 3.0 * slot, 30.0, 0.275]))

    return {
        "stage": stage,
        "start_xy_m": start,
        "goal_xy_m": goal,
        "checkpoints_xy_m": checkpoints,
        "yaw_rad": yaw,
        "distance_m": math.dist(start, goal),
        "max_seconds": STAGE_SPECS[stage]["max_seconds"],
        "obstacle_profile": STAGE_SPECS[stage]["obstacles"],
        "obstacles": {name: position for name, position in obstacles},
    }


def passes_gate(stage, aggregate):
    """Return (passed, reasons) for a held-out episode aggregate."""
    if stage not in STAGE_GATES:
        raise ValueError("Unknown curriculum stage: " + str(stage))
    gate = STAGE_GATES[stage]
    reasons = []
    if aggregate.get("episodes", 0) <= 0:
        reasons.append("no_validation_episodes")
        return False, reasons
    if aggregate.get("success_rate", 0.0) < gate["min_success_rate"]:
        reasons.append("success_rate_below_gate")
    if aggregate.get("collision_rate", 1.0) > 0.0:
        reasons.append("collision_observed")
    if aggregate.get("unsafe_proposal_rate", 1.0) > gate["max_unsafe_proposal_rate"]:
        reasons.append("unsafe_proposal_rate_above_gate")
    return not reasons, reasons


def curriculum_reward_terms(progress_m, local_goal_reached, success, collision,
                            unsafe_proposal, step_clearance_m, no_progress_s,
                            mean_squared_action_delta, waiting=False):
    """Bounded shaping terms; the action guard remains the actual safety gate."""
    progress = float(progress_m)
    clearance = float(step_clearance_m)
    no_progress = float(no_progress_s)
    smoothness = max(0.0, float(mean_squared_action_delta))
    near_cost = 0.04 * max(0.0, min(1.0, (0.45 - clearance) / 0.45))
    no_progress_cost = 0.008 * max(0.0, min(1.0, (no_progress - 2.0) / 8.0))
    return {
        "progress": 10.0 * progress,
        "local_goal": 3.0 * float(bool(local_goal_reached)),
        "success": 20.0 * float(bool(success)),
        "collision": -20.0 * float(bool(collision)),
        "unsafe": -0.12 * float(bool(unsafe_proposal)),
        "clearance": -near_cost,
        "time": 0.0 if waiting else -0.002,
        "no_progress": 0.0 if waiting else -no_progress_cost,
        "smoothness": 0.0 if waiting else -0.01 * smoothness,
    }
