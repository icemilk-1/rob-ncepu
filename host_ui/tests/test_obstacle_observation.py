"""Synthetic ray observations and adapter failures, without hardware I/O."""
import math
from types import SimpleNamespace as NS

from lite2_sim.hardware.obstacle_observation import cloud_observation
from lite2_sim.hardware.obstacle_sensor_node import ObstacleSensor
from lite2_sim.hardware.obstacle_guard import guard_velocity
from host_ui.tests.test_obstacle_guard import scenario


def rays():
    columns = []
    for angle in (-0.1, 0.0, 0.1):
        columns.append([(3 * math.cos(angle), 3 * math.sin(angle), height - 0.5)
                        for height in [index * 0.1 for index in range(11)]])
    return columns


def observation(columns=None):
    model = dict(verified=True, minimum_obstacle_height_m=0.6,
                 minimum_obstacle_width_m=0.5, max_angular_gap_rad=0.15,
                 min_range_m=0.1, max_range_m=2, radial_step_m=0.1,
                 sensor_timeout_s=0.5, obstacle_max_height_m=1.0)
    matrix = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0.5], [0, 0, 0, 1]]
    floor = dict(verified=True, plane=[0, 0, 1, 0], uncertainty_m=0.01)
    return cloud_observation(rays() if columns is None else columns,
                             matrix, floor, model, 10, 10.1)


def test_actual_returns_produce_finite_regions_and_missing_column_leaves_gap():
    result = observation()
    assert result["valid"], result
    assert result["ray_coverage"]["regions"]
    missing = rays()
    missing[1] = [(float("nan"), 0, 0)]
    assert not observation(missing)["valid"]


def test_guard_requires_sensor_alignment_error_in_its_margin():
    cfg, _, motion = scenario()
    cfg.update(obstacle_detection_height_m=0.6, obstacle_detection_width_m=0.5)
    obs = observation()
    obs["ray_coverage"]["required_margin_m"] = 0.2
    v, w, info = guard_velocity((0.1, 0), 10.1, obs, cfg, motion)
    assert (v, w) == (0, 0)
    assert info["reason"] == "insufficient_alignment_margin"


def test_node_entry_rejects_unverified_profile_and_invalidates_cached_output():
    sent = []
    now = [10.0]
    sensor = ObstacleSensor({}, lambda *a, **k: (), sent.append,
                            lambda: 100.0, clock=lambda: now[0])
    message = NS(header=NS(stamp=NS(to_sec=lambda: 100.0)))
    sensor.on_cloud(message)
    sensor.process_latest()
    assert sent[-1]["valid"] is False
    assert sent[-1]["reason"] == "unverified_profile"
    sensor.last_valid_received = 10.0
    now[0] = 11.0
    sensor.watchdog()
    assert sent[-1]["reason"] == "sensor_timeout"
