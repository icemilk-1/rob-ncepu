"""Synthetic geometry contracts only; these parameters are not Lite2 calibration."""
import ast
import math
from pathlib import Path

import pytest

from lite2_sim.hardware.obstacle_guard import guard_velocity, project_obstacles


def scenario(**patch):
    cfg = dict(calibrated=True, front_m=0.3, rear_m=0.3, half_width_m=0.2,
               margin_m=0.05, reaction_time_s=0.2, linear_decel_m_s2=0.5,
               angular_decel_rad_s2=0.5, max_linear_m_s=1.0,
               max_angular_rad_s=1.0, sensor_timeout_s=0.5, motion_timeout_s=0.3)
    cfg.update(patch)
    obs = dict(valid=True, received=10.0, frame="base_link", points=[],
               coverage=[(-3, -3), (3, -3), (3, 3), (-3, 3)])
    motion = dict(received=10.0, linear_m_s=0.0, angular_rad_s=0.0)
    return cfg, obs, motion


def result(request, cfg, obs, motion, now=10.1):
    return guard_velocity(request, now, obs, cfg, motion)


def reason(*args, **kwargs):
    v, w, diagnostic = result(*args, **kwargs)
    assert (v, w) == (0.0, 0.0)
    return diagnostic["reason"]


def test_clear_observed_sweep_preserves_requested_velocity():
    cfg, obs, motion = scenario()
    v, w, diagnostic = result((0.5, 0), cfg, obs, motion)
    assert (v, w) == (0.5, 0)
    assert diagnostic["reason"] == "clear"
    assert diagnostic["stopping_distance_m"] == pytest.approx(0.35)


def test_reverse_checks_rear_sweep_and_requires_verified_coverage():
    cfg, obs, motion = scenario(max_reverse_m_s=0.10,
                                obstacle_detection_height_m=0.1,
                                obstacle_detection_width_m=0.1)
    assert reason((-0.10, 0), cfg, obs, motion) == "insufficient_coverage"
    obs["ray_coverage"] = dict(
        model="finite_ray_regions_v1", verified=True,
        minimum_obstacle_height_m=0.05, minimum_obstacle_width_m=0.05,
        regions=[obs["coverage"]])
    assert result((-0.10, 0), cfg, obs, motion)[:2] == (-0.10, 0)
    assert reason((-0.11, 0), cfg, obs, motion) == "command_out_of_range"
    obs["points"] = [(-0.37, 0)]
    assert reason((-0.10, 0), cfg, obs, motion) == "obstacle"
    motion["linear_m_s"] = -0.10
    assert reason((0.05, 0), cfg, obs, motion) == "obstacle"


def test_obstacle_beyond_reaction_distance_but_inside_braking_distance_stops():
    cfg, obs, motion = scenario()
    # Front tip .3, reaction .1, braking .25, margin .05 => .70m.
    obs["points"] = [(0.65, 0)]
    assert reason((0.5, 0), cfg, obs, motion) == "obstacle"
    obs["points"] = [(0.75, 0)]
    assert result((0.5, 0), cfg, obs, motion)[2]["reason"] == "clear"


def test_actual_residual_speed_is_used_when_request_is_slower():
    cfg, obs, motion = scenario()
    obs["points"] = [(0.65, 0)]
    assert result((0.1, 0), cfg, obs, motion)[2]["reason"] == "clear"
    motion["linear_m_s"] = 0.5
    assert reason((0.1, 0), cfg, obs, motion) == "obstacle"


def test_body_obstacle_and_turn_corner_sweep_stop():
    cfg, obs, motion = scenario()
    obs["points"] = [(0.1, 0.1)]
    assert reason((0.5, 0), cfg, obs, motion) == "obstacle"
    # Outside stationary body width, but a corner swings into it when rotating.
    obs["points"] = [(0.1, 0.34)]
    assert result((0.1, 0), cfg, obs, motion)[2]["reason"] == "clear"
    assert reason((0, 1.0), cfg, obs, motion) == "obstacle"


def test_forward_only_camera_coverage_cannot_authorize_turn_or_blind_body():
    cfg, obs, motion = scenario()
    obs["coverage"] = [(0.3, -0.5), (3, -0.5), (3, 0.5), (0.3, 0.5)]
    assert reason((0, 0.5), cfg, obs, motion) == "insufficient_coverage"
    assert reason((0.5, 0), cfg, obs, motion) == "insufficient_coverage"


@pytest.mark.parametrize("patch,expected", [
    ({"calibrated": False}, "uncalibrated"),
    ({"front_m": None}, "invalid_calibration"),
    ({"linear_decel_m_s2": 0}, "invalid_calibration"),
    ({"margin_m": float("nan")}, "invalid_calibration"),
])
def test_missing_calibration_cannot_enable_movement(patch, expected):
    cfg, obs, motion = scenario(**patch)
    assert reason((0.5, 0), cfg, obs, motion) == expected


@pytest.mark.parametrize("patch,expected", [
    ({"valid": False}, "invalid_observation"),
    ({"frame": "camera_optical_frame"}, "invalid_observation"),
    ({"received": 9}, "stale_observation"),
    ({"received": 11}, "stale_observation"),
    ({"points": [(float("nan"), 0)]}, "invalid_geometry"),
    ({"points": None}, "invalid_geometry"),
    ({"coverage": []}, "invalid_coverage"),
])
def test_missing_bad_or_stale_sensor_input_stops(patch, expected):
    cfg, obs, motion = scenario()
    obs.update(patch)
    assert reason((0.5, 0), cfg, obs, motion) == expected


def test_nonconvex_and_self_crossed_coverage_do_not_invent_free_space():
    cfg, obs, motion = scenario()
    obs["coverage"] = [(-3, -3), (3, -3), (0, 0), (3, 3), (-3, 3)]
    assert reason((0.5, 0), cfg, obs, motion) == "invalid_coverage"
    pentagon = [(3 * math.cos(i * 2 * math.pi / 5),
                 3 * math.sin(i * 2 * math.pi / 5)) for i in range(5)]
    obs["coverage"] = [pentagon[i] for i in (0, 2, 4, 1, 3)]
    assert reason((0.5, 0), cfg, obs, motion) == "invalid_coverage"


def test_clockwise_coverage_is_supported_without_expanding_it():
    cfg, obs, motion = scenario()
    obs["coverage"].reverse()
    assert result((0.5, 0), cfg, obs, motion)[2]["reason"] == "clear"


def test_reverse_invalid_motion_and_out_of_range_requests_stop():
    cfg, obs, motion = scenario()
    assert reason((-0.1, 0), cfg, obs, motion) == "reverse_disabled"
    assert reason((2, 0), cfg, obs, motion) == "command_out_of_range"
    motion["received"] = 9
    assert reason((0.5, 0), cfg, obs, motion) == "invalid_motion"
    motion.update(received=10, linear_m_s=-0.1)
    assert reason((0.5, 0), cfg, obs, motion) == "reverse_motion"


def test_floor_projection_discards_only_samples_outside_explicit_height_band():
    projected = project_obstacles(
        [(0.5, 0, 0), (0.5, 0, 0.05), (0.6, 0.1, 0.10),
         (0.8, 0, 2), (float("nan"), 0, 0.2)],
        (0, 0, 1, 0), (0.05, 1))
    assert projected["points"] == [(0.5, 0), (0.6, 0.1)]
    assert projected["invalid_samples"] == 1
    # No output point is not evidence that a sensor observed free space.
    assert "valid" not in projected and "coverage" not in projected
    with pytest.raises(ValueError):
        project_obstacles([], (0, 1, 0, 0), (0.05, 1))


def test_module_parses_for_deployed_python36():
    source = Path("lite2_sim/hardware/obstacle_guard.py").read_text(encoding="utf-8")
    ast.parse(source, feature_version=(3, 6))


def test_large_observation_stops_inside_computation_budget():
    cfg, obs, motion = scenario()
    obs["points"] = [(8.0, 8.0)] * 2048
    calls = [0]

    def clock():
        calls[0] += 1
        return calls[0] * 0.0005

    v, w, diagnostic = guard_velocity((0.5, 0), 10.1, obs, cfg, motion,
                                      deadline=0.02, clock=clock)
    assert (v, w) == (0.0, 0.0)
    assert diagnostic["reason"] == "decision_timeout"
    assert calls[0] <= 41


def test_caller_deadline_can_expire_before_geometry_starts():
    cfg, obs, motion = scenario()
    assert guard_velocity((0.5, 0), 10.1, obs, cfg, motion,
                          deadline=5.0, clock=lambda: 5.0) == (
        0.0, 0.0, {"reason": "decision_timeout"})


@pytest.mark.parametrize("v,w", [(0.5, 0.8), (0.5, -0.8), (0.2, 1.0), (0, -1.0)])
def test_dense_independent_braking_motion_fits_conservative_sweep(v, w):
    cfg, obs, motion = scenario()
    motion.update(linear_m_s=v, angular_rad_s=w)
    # Independently integrate deceleration, rather than duplicating guard geometry.
    x = y = yaw = elapsed = 0.0
    dt = 0.005
    samples = []
    while elapsed <= 2.3:
        braking = max(0.0, elapsed - cfg["reaction_time_s"])
        speed = max(0.0, v - braking * cfg["linear_decel_m_s2"])
        turn = math.copysign(max(0.0, abs(w) - braking * cfg["angular_decel_rad_s2"]), w)
        x += speed * math.cos(yaw) * dt
        y += speed * math.sin(yaw) * dt
        yaw += turn * dt
        if int(elapsed / dt) % 20 == 0:
            for bx, by in ((0.3, 0.2), (0.3, -0.2), (-0.3, 0.2), (-0.3, -0.2)):
                samples.append((x + bx * math.cos(yaw) - by * math.sin(yaw),
                                y + bx * math.sin(yaw) + by * math.cos(yaw)))
        elapsed += dt
    for point in samples:
        obs["points"] = [point]
        assert reason((v, w), cfg, obs, motion) == "obstacle"
