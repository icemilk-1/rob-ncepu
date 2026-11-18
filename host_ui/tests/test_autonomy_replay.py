"""Offline integration acceptance, with occlusion and independent collision checks."""
import pytest

from host_ui.app.types import GridMap
from host_ui.tools.verify_autonomy_replay import (
    reveal_scan, run_replay, truth_clearance_mask, truth_segment_clear,
)


def test_scan_does_not_reveal_cells_through_wall():
    truth = GridMap(12, 8, 0.1, data=bytes(96))
    for y in range(truth.height):
        truth.set(5, y, 100)
    observed = GridMap(truth.width, truth.height, truth.resolution)
    assert reveal_scan(truth, observed, (0.25, 0.45, 0.0), 2.0) > 0
    assert observed.at(4, 4) == 0
    assert observed.at(5, 4) == 100
    assert observed.at(6, 4) == -1
    assert observed.at(10, 7) == -1


def test_independent_truth_audit_rejects_thin_obstacle_crossing_and_outside():
    truth = GridMap(10, 10, 0.1, data=bytes(100))
    truth.set(5, 5, 100)
    blocked = truth_clearance_mask(truth, 0.1)
    # Endpoints are free, but the complete segment crosses the inflated obstacle.
    assert not truth_segment_clear(truth, blocked, (0.15, 0.55), (0.85, 0.55))
    assert truth_segment_clear(truth, blocked, (0.15, 0.15), (0.85, 0.15))
    assert not truth_segment_clear(truth, blocked, (0.15, 0.15), (-0.1, 0.15))


def test_exploration_discovers_both_rooms_and_stops_without_collision():
    report = run_replay()
    assert report["ok"], report
    assert report["evidence_scope"] == "software_simulation"
    assert report["real_robot_validated"] is False
    assert report["checks"]["crossed_doorway"]
    assert report["collision_count"] == 0
    assert report["goals_arrived"] >= 3
    assert report["known_cells"] > report["initial_known_cells"]
    assert report["free_space_coverage"] >= 0.85
    assert report["distance_m"] >= 2.0
    assert report["final_command"] == [0.0, 0.0]
    assert report["terminal_state"] in ("completed", "limited")


def test_replay_step_budget_is_failed_acceptance_with_zero_final_command():
    report = run_replay(max_steps=1)
    assert not report["ok"]
    assert report["termination_reason"] == "step_limit"
    assert not report["checks"]["bounded_termination"]
    assert report["checks"]["stopped"]
    assert report["final_command"] == [0.0, 0.0]


@pytest.mark.parametrize("options", [{"max_steps": 0}, {"dt": 1.0},
                                     {"sensor_range_m": float("nan")}])
def test_replay_rejects_invalid_limits(options):
    with pytest.raises(ValueError):
        run_replay(**options)
