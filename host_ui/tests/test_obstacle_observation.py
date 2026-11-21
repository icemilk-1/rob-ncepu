"""Synthetic ray observations and adapter failures, without hardware I/O."""
import math
import struct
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


def test_numpy_ordered_columns_matches_pure_python_layout():
    from lite2_sim.hardware.obstacle_sensor_node import _ordered_columns
    rows, columns = 2, 4
    chunks = []
    for ring in range(rows):
        for column in range(columns):
            chunks.append(struct.pack("<fff", float(column), float(ring), 0.0)
                          + b"\x00\x00\x00\x00")
    message = NS(width=columns, height=rows, point_step=16, row_step=16 * columns,
                 data=b"".join(chunks), is_bigendian=False,
                 fields=[NS(name="x", offset=0, datatype=7), NS(name="y", offset=4, datatype=7),
                         NS(name="z", offset=8, datatype=7), NS(name="i", offset=12, datatype=7)])
    layout = dict(verified=True, rows=rows, columns=columns, order="row_major")
    result = _ordered_columns(
        message, lambda *a, **k: (_ for _ in ()).throw(AssertionError("fallback used")), layout)
    assert len(result) == columns
    assert result[1][0] == (1.0, 0.0, 0.0)
    assert result[1][1] == (1.0, 1.0, 0.0)
    assert len(_ordered_columns(message, None, dict(layout, decimate=2))) == 2
    reversed_result = _ordered_columns(message, None, dict(layout, azimuth_order="decreasing"))
    assert reversed_result[0][0] == (3.0, 0.0, 0.0)


def test_cloud_waits_for_later_odometry_bracket():
    sent = []
    sensor = ObstacleSensor({"verified": True}, lambda *a, **k: (), sent.append,
                            lambda: 100.0, clock=lambda: 10.0)
    observation = dict(valid=True, frame="base_link", received=10.0, points=[],
                       ray_coverage=dict(model="finite_ray_regions_v1", verified=True,
                                         minimum_obstacle_height_m=0.1,
                                         minimum_obstacle_width_m=0.1,
                                         regions=[[[0, 0], [1, 0], [1, 1]]]))
    sensor._process = lambda message, odometry: observation
    sensor.on_cloud(NS(header=NS(stamp=NS(to_sec=lambda: 10.0))))
    sensor.on_odometry(NS(header=NS(stamp=NS(to_sec=lambda: 9.9))))
    sensor.process_latest()
    assert sent == []
    sensor.on_odometry(NS(header=NS(stamp=NS(to_sec=lambda: 10.1))))
    sensor.process_latest()
    assert sent and sent[-1]["valid"] is True


def test_points_beyond_max_range_are_not_occupied_but_still_clip_rays():
    far = observation()
    assert far["valid"], far
    assert far["points"] == []
    near = rays()
    for column in near:
        for index, point in enumerate(column):
            column[index] = (point[0] / 3.0, point[1] / 3.0, point[2])
    result = observation(near)
    assert result["valid"], result
    assert result["points"]
    for x, y in result["points"]:
        assert math.hypot(x, y) <= 2.0 + 1e-9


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
    sensor.on_odometry(NS(header=NS(stamp=NS(to_sec=lambda: 100.1))))
    sensor.process_latest()
    assert sent[-1]["valid"] is False
    assert sent[-1]["reason"] == "unverified_profile"
    sensor.last_valid_received = 10.0
    now[0] = 11.0
    sensor.watchdog()
    assert sent[-1]["reason"] == "sensor_timeout"
