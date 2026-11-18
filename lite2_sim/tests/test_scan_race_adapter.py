"""Specific regressions for SCAN import, swept collision and bounded recovery."""

import math

import numpy as np
import pytest

from navigation_core.contracts import NavigationDecisionObservation
from navigation_core.race_stages import RaceStageManager
from navigation_core.scan_adapter import ScanPlannerAdapter, sample_bspline
from navigation_core.spatial_guard import BodyEnvelope, ObservedVoxelMap, SpatialGuard, njit


def guard():
    return SpatialGuard(BodyEnvelope([-.30, -.22, -.23], [.30, .22, .23], .05,
                                    "existing_simulation_envelope_pending_measurement"))


def known_map(occupied=()):
    free = [(x, y, z) for x in range(-12, 25) for y in range(-12, 13) for z in range(-12, 13)]
    return ObservedVoxelMap(.1, "map", 1, occupied, free)


def voxel_map_with_wall(wall_y, wall_x=8, half_y=20):
    """Known-free straight test corridor with one fixed voxel wall."""
    free = [(x, y, z) for x in range(-8, 81) for y in range(-half_y, half_y+1)
            for z in range(-8, 17)]
    occupied = [(wall_x, y, z) for y in range(-half_y, half_y+1) for z in range(-8, 17)
                if abs((y+.5)*.1) >= wall_y]
    return ObservedVoxelMap(.1, "map", 1, occupied, free)


def test_unknown_and_missing_and_future_maps_stop():
    poses = [[0, 0, 0, 0, 0, 0]]
    assert guard().check(poses, ObservedVoxelMap(.1, "map", 1), 1, "map")["reason"] == "unknown_body_volume"
    assert not guard().check(poses, None, 1, "map")["safe"]
    assert not guard().check(poses, known_map(), .9, "map")["safe"]
    assert not guard().check(poses, known_map(), 2, "map")["safe"]


def test_invalid_map_pose_transform_fails_closed():
    observation = moving_observation()
    observation.pose_map_valid = False
    result = ScanPlannerAdapter({}, guard()).step(observation)
    assert result.command.is_zero
    assert result.reason == "missing_verified_input_identity"


@pytest.mark.parametrize("cell", [(2, 0, 0), (0, 0, 2), (0, 2, 0)])
def test_front_roof_side_collision(cell):
    result = guard().check([[0, 0, 0, 0, 0, 0]], known_map([cell]), 1, "map")
    assert not result["safe"]
    assert result["reason"] == "occupied_body_volume"


def test_between_waypoint_collision_and_rotation_sweep():
    assert not guard().check([[0, 0, 0, 0, 0, 0], [2, 0, 0, 0, 0, 0]],
                             known_map([(10, 0, 0)]), 1, "map")["safe"]
    narrow = SpatialGuard(BodyEnvelope([-.5, -.05, -.05], [.5, .05, .05], 0, "test"))
    points = [[0, 0, 0, 0, 0, 0], [0, 0, 0, 0, 0, math.pi/2]]
    assert not narrow.check(points, known_map([(3, 3, 0)]), 1, "map")["safe"]


def test_tilt_exposes_roof_and_finite_inputs_required():
    poses = [[0, 0, 0, 0, math.pi/4, 0]]
    assert not guard().check(poses, known_map([(0, 0, 3)]), 1, "map")["safe"]
    assert not guard().check([[float("nan")]*6], known_map(), 1, "map")["safe"]


def test_bspline_degree_and_knots_match_linear_analytic():
    times, points = sample_bspline([[0, 0, 0], [1, 2, 3]], [0, 0, 1, 1], 1, .25)
    np.testing.assert_allclose(points, np.outer(times, [1, 2, 3]))
    with pytest.raises(ValueError):
        sample_bspline([[0, 0, 0]], [0, 1], 3)


def test_adapter_fails_closed_without_upstream_and_rejects_identity_change():
    adapter = ScanPlannerAdapter({}, guard())
    observation = NavigationDecisionObservation(1, "test", "s", pose_map=(0, 0, 0), map_frame_id="map",
                                                pose_map_valid=True, pose_map_timestamp_s=1,
                                                path_version="p", map_version="m")
    assert adapter.step(observation).command.is_zero
    observation.metadata["scan_trajectory"] = {"session_id": "different"}
    assert adapter.step(observation).reason == "trajectory_identity_mismatch"


def test_emergency_hold_bspline_cannot_become_forward_motion():
    observation = NavigationDecisionObservation(1, "test", "s", pose_map=(0, 0, 0),
        pose_map_valid=True, pose_map_timestamp_s=1, map_frame_id="map", path_frame_id="map",
        path_version="p", map_version="m", goal=(2, 0),
        metadata=dict(body_pose_xyzrpy=[0, 0, 0, 0, 0, 0], support_valid=True,
                      spatial_map=known_map(), scan_trajectory=dict(session_id="s", clock_id="test",
                      path_version="p", map_version="m", frame_id="map", timestamp_s=1,
                      poses_xyzrpy=[[0, 0, 0, 0, 0, 0]]*5)))
    result = ScanPlannerAdapter({}, guard()).step(observation)
    assert result.command.is_zero
    assert result.reason == "scan_stationary_hold"


def moving_observation():
    return NavigationDecisionObservation(1, "test", "s", pose_map=(0, 0, 0),
        pose_map_valid=True, pose_map_timestamp_s=1, map_frame_id="map", path_frame_id="map",
        path_version="p", map_version="m", goal=(1, 0),
        metadata=dict(body_pose_xyzrpy=[0, 0, 0, 0, 0, 0], support_valid=True,
                      spatial_map=known_map(), scan_trajectory=dict(session_id="s", clock_id="test",
                      path_version="p", map_version="m", frame_id="map", timestamp_s=1,
                      poses_xyzrpy=[[0, 0, 0, 0, 0, 0], [.5, 0, 0, 0, 0, 0]])))


def test_verified_clear_volume_reaches_existing_tracker_with_shadow_identity():
    result = ScanPlannerAdapter({}, guard()).step(moving_observation())
    assert result.status == "suggested"
    assert result.command.linear_x_m_s > 0
    assert result.debug["spatial_guard"]["safe"]
    assert result.debug["command_spatial_guard"]["safe"]
    assert result.debug["motion_output_enabled"] is False


def test_s0_open_flat_produces_nonzero_candidate():
    result = ScanPlannerAdapter({}, guard()).step(moving_observation())
    assert result.status == "suggested"
    assert result.command.linear_x_m_s > 0


def test_s0_fixed_obstacle_rejects_swept_body():
    result = guard().check([[0, 0, 0, 0, 0, 0], [.5, 0, 0, 0, 0, 0]],
                           known_map([(2, 0, 0)]), 1, "map")
    assert result["safe"] is False
    assert result["reason"] == "occupied_body_volume"


def test_s0_invalid_tf_rejects_candidate():
    observation = moving_observation()
    observation.pose_map_valid = False
    result = ScanPlannerAdapter({}, guard()).step(observation)
    assert result.command.is_zero
    assert result.reason == "missing_verified_input_identity"


def test_open_flat_known_free_volume_accepts_motion_candidate():
    result = ScanPlannerAdapter({}, guard()).step(moving_observation())
    assert result.status == "suggested"
    assert result.command.linear_x_m_s > 0
    assert result.debug["spatial_guard"]["safe"]


def test_fixed_wall_intersecting_swept_body_is_rejected():
    result = guard().check([[0, 0, 0, 0, 0, 0], [1.2, 0, 0, 0, 0, 0]],
                           known_map([(5, 0, 0)]), 1, "map")
    assert not result["safe"]
    assert result["reason"] == "occupied_body_volume"


def test_wide_corridor_is_clear_but_body_width_narrow_corridor_is_not():
    wide = SpatialGuard(BodyEnvelope([-.30, -.22, -.23], [.30, .22, .23], .05, "test"))
    poses = [[0, 0, 0, 0, 0, 0], [2, 0, 0, 0, 0, 0]]
    wide_map = voxel_map_with_wall(1.0)
    assert wide.check(poses, wide_map, 1, "map")["safe"]
    narrow_map = voxel_map_with_wall(.25)
    result = wide.check(poses, narrow_map, 1, "map")
    assert not result["safe"]
    assert result["reason"] == "occupied_body_volume"


def test_compiled_ray_rasterization_matches_reference_voxels():
    origin = np.array([.13, -.07, .24])
    endpoints = np.array([[1.01, .22, .77], [-.31, .82, .14], [.45, -.9, .55]])
    expected_free, expected_occupied = set(), set()
    for point in endpoints:
        count = max(1, int(math.ceil(np.linalg.norm(point-origin)/(.1*.4))))
        cells = np.floor(np.linspace(origin, point, count+1)/.1).astype(int)
        expected_free.update(map(tuple, cells[:-1]))
        expected_occupied.add(tuple(cells[-1]))
    expected_free.difference_update(expected_occupied)
    voxels = ObservedVoxelMap(.1, "map", 1)
    voxels.integrate_rays(origin, endpoints)
    if voxels._dense_state is None:
        assert voxels.free == expected_free
        assert voxels.occupied == expected_occupied
    else:
        occupied = set(map(tuple, np.argwhere(voxels._dense_state == 2)+voxels._dense_lower_idx))
        free = set(map(tuple, np.argwhere(voxels._dense_state == 1)+voxels._dense_lower_idx))
        assert occupied == expected_occupied
        assert free == expected_free


def test_support_ray_is_distinct_from_free_and_obstacle_and_clears_its_ray():
    origin = [0, 0, .388]
    endpoint = [[1, 0, 0]]
    voxels = ObservedVoxelMap(.1, "map", 1)
    voxels.integrate_rays(origin, endpoint, support_mask=[True])
    assert (10, 0, 0) in voxels.support
    assert (5, 0, 1) in voxels.free
    assert (10, 0, 0) not in voxels.occupied

    conflict = ObservedVoxelMap(.1, "map", 1)
    conflict.integrate_rays(origin, endpoint*2, support_mask=[True, False])
    assert (10, 0, 0) in conflict.occupied
    assert (10, 0, 0) not in conflict.support


def test_verified_support_only_clears_margin_band_below_physical_body():
    supported_map = ObservedVoxelMap(.05, "map", 1,
        free=[(x, y, z) for x in range(-20, 21) for y in range(-20, 21)
              for z in range(0, 21) if (x, y, z) != (0, 0, 0)], support=[(0, 0, 0)])
    pose = [[0, 0, .32, 0, 0, 0]]
    assert guard().check(pose, supported_map, 1, "map")["reason"] == "unverified_support_surface"
    verified = guard().check(pose, supported_map, 1, "map", support_valid=True)
    assert verified["safe"]
    assert verified["support_cells"] > 0
    assert verified["support_body_intersections"] == 0

    intersecting = ObservedVoxelMap(.05, "map", 1,
        free=[(x, y, z) for x in range(-20, 21) for y in range(-20, 21)
              for z in range(0, 21) if (x, y, z) != (0, 0, 2)], support=[(0, 0, 2)])
    result = guard().check(pose, intersecting, 1, "map", support_valid=True)
    assert not result["safe"]
    assert result["reason"] == "support_surface_intersects_body"


def test_incremental_ray_batches_preserve_occupied_wins_and_union():
    origin = [0, 0, 0]
    voxels = ObservedVoxelMap(.1, "map", 1)
    voxels.integrate_rays(origin, [[1, 0, 0]])
    voxels.integrate_rays(origin, [[0, 1, 0]])
    assert (10, 0, 0) in voxels.occupied
    assert (0, 10, 0) in voxels.occupied
    assert (5, 0, 0) in voxels.free


def test_compiled_dense_accumulator_accepts_later_support_ray_batch():
    if njit is None:
        pytest.skip("Numba accelerator is optional")

    voxels = ObservedVoxelMap(.05, "map", 1)
    voxels.integrate_rays([0, 0, 0], [[1, 1, 0]])
    assert voxels._dense_state is not None
    obstacle_cell = tuple(np.floor(np.array([1, 1, 0])/.05).astype(int))
    support_cell = tuple(np.floor(np.array([.5, .5, 0])/.05).astype(int))

    voxels.timestamp_s = 2
    voxels.integrate_rays([0, 0, 0], [[.5, .5, 0]], support_mask=[True])

    obstacle_local = np.array(obstacle_cell) - voxels._dense_lower_idx
    support_local = np.array(support_cell) - voxels._dense_lower_idx
    assert voxels._dense_state[tuple(obstacle_local)] == 2
    assert voxels._dense_state[tuple(support_local)] == 3


def test_python_fusion_retains_support_when_free_ray_crosses_it(monkeypatch):
    import navigation_core.spatial_guard as spatial_guard
    monkeypatch.setattr(spatial_guard, "njit", None)
    voxels = ObservedVoxelMap(.1, "map", 1)
    voxels.integrate_rays([0, 0, 0], [[.5, 0, 0], [1., 0, 0]],
                          support_mask=[True, False])
    assert (5, 0, 0) in voxels.support
    assert (5, 0, 0) not in voxels.free
    voxels.integrate_rays([0, 0, 0], [[2., 0, 0]])
    assert (5, 0, 0) in voxels.support
    assert (5, 0, 0) not in voxels.free
    voxels.integrate_rays([0, 0, 0], [[.5, 0, 0]])
    assert (5, 0, 0) in voxels.occupied
    assert (5, 0, 0) not in voxels.support


def test_compiled_dense_accumulator_grows_without_sparse_fallback():
    if njit is None:
        pytest.skip("Numba accelerator is optional")

    voxels = ObservedVoxelMap(.1, "map", 1)
    voxels.integrate_rays([0, 0, 0], [[1, 0, 0], [.5, 0, 0]],
                          support_mask=[False, True])
    assert voxels._dense_state is not None
    old_lower = voxels._dense_lower_idx.copy()
    obstacle_cell = np.array([10, 0, 0])
    support_cell = np.array([5, 0, 0])

    voxels.timestamp_s = 2
    voxels.integrate_rays([0, 0, 0], [[4, 0, 0]])

    assert voxels._dense_state is not None
    assert not voxels._occupied and not voxels._free and not voxels._support
    assert np.any(voxels._dense_lower_idx < old_lower)
    obstacle_local = obstacle_cell-voxels._dense_lower_idx
    support_local = support_cell-voxels._dense_lower_idx
    unknown_local = np.array([50, 0, 0])-voxels._dense_lower_idx
    assert voxels._dense_state[tuple(obstacle_local)] == 2
    assert voxels._dense_state[tuple(support_local)] == 3
    assert voxels._dense_state[tuple(unknown_local)] == 0


def test_max_range_truncation_keeps_distant_volume_unknown():
    voxels = ObservedVoxelMap(.1, "map", 1)
    voxels.integrate_rays([0, 0, 0], [[2, 0, 0]], max_range_m=.5)
    assert voxels._dense_state is not None or not voxels.occupied
    guard_result = guard().check([[1, 0, 0, 0, 0, 0]], voxels, 1, "map")
    assert not guard_result["safe"]
    assert guard_result["reason"] == "unknown_body_volume"


@pytest.mark.parametrize("field,reason", [
    ("support", "unverified_support_surface"),
    ("version", "trajectory_identity_mismatch"),
    ("time", "stale_scan_trajectory"),
    ("height", "requires_unvalidated_body_motion"),
])
def test_motion_candidate_rejections(field, reason):
    observation = moving_observation()
    data = observation.metadata["scan_trajectory"]
    if field == "support":
        observation.metadata["support_valid"] = False
    elif field == "version":
        data["path_version"] = "old"
    elif field == "time":
        data["timestamp_s"] = 0
    else:
        data["poses_xyzrpy"][1][2] = .1
    result = ScanPlannerAdapter({}, guard()).step(observation)
    assert result.command.is_zero
    assert result.reason == reason


def test_stage_blockage_requires_new_path_and_bounded_retry():
    stages = RaceStageManager(["ramp", "tunnel"], retry_limit=2)
    assert stages.update(1, True, "p1", True)["state"] == "tracking"
    assert stages.update(2, True, "p1", False)["stop_required"]
    assert stages.update(3, True, "p1", True)["stop_required"]
    assert stages.update(4, True, "p2", True)["state"] == "tracking"
    assert stages.update(5, True, "p2", False)["state"] == "operator_required"
    assert stages.update(6, True, "p3", True)["stop_required"]


def test_stage_requires_observation_and_completion_evidence():
    stages = RaceStageManager(["ramp", "tunnel"])
    assert stages.update(1, False, stage_passed=True)["stage_id"] == "ramp"
    stages.update(2, True, "p", True)
    assert stages.update(3, True, "p", True, stage_passed=True)["stage_id"] == "tunnel"
    assert stages.update(100, True, "q", True)["state"] == "operator_required"
