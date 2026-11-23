from types import SimpleNamespace

import numpy as np
import pytest

from navigation_core.artifacts import save_map
from navigation_core.course import validate_course
from navigation_core.depth import DepthObservation
from navigation_core.local_policy import LocalObservationEncoder, guarded_policy_command
from navigation_core.multimodal import MultimodalNavigationObservation, load_observation, save_observation
from navigation_core.session import NavigationSession
from navigation_core.terrain import TerrainGrid


def test_cancelled_session_issues_expiring_zero_and_cannot_restart():
    config = {"field_size_m": (4, 4), "lidar": {"min_range_m": 0.1},
              "navigation": {"grid_resolution_m": 0.1, "robot_radius_m": 0.2,
                             "max_linear_speed_m_s": 0.3, "goal_xy_m": [1, 1],
                             "command_timeout_s": 0.25}}
    session = NavigationSession(config, [0, 0, 0])
    command = session.tick(1.0, cancelled=True)
    assert session.finished and session.status == "cancelled"
    assert (command.linear_x_m_s, command.angular_z_rad_s, command.expires_at_s) == (0, 0, 1.25)
    with pytest.raises(ValueError, match="cancelled"):
        session.set_goal((2, 0), 2.0)


def test_terrain_hazard_blocks_free_cell_and_exports_grid(tmp_path):
    grid = TerrainGrid((4, 4), 0.1, {})
    grid.log_odds.fill(-1)
    x, y = grid.world_to_cell(0, 0)
    grid.terrain_hazard[y, x] = True
    assert grid.inflated(0, 0.8)[y, x]
    assert not grid.traversable_step_mask().any()
    save_map(grid, tmp_path, [], (0, 0), None, 0.2, 0.8)
    assert (tmp_path / "slam_map.pgm").read_bytes().startswith(b"P5\n")
    assert "image: slam_map.pgm" in (tmp_path / "slam_map.yaml").read_text()


def test_course_requires_finish_and_unique_stage_ids():
    stage = {"id": "a", "kind": "finish", "timeout_s": 2,
             "checkpoints": [{"xy_m": [0, 0], "radius_m": 0.1}]}
    validate_course({"stages": [stage]})
    with pytest.raises(ValueError, match="finish"):
        validate_course({"stages": [dict(stage, kind="traverse")]})
    with pytest.raises(ValueError, match="unique"):
        validate_course({"stages": [stage, stage]})


def test_depth_and_multimodal_capture_preserve_mask_and_timing(tmp_path):
    with pytest.raises(ValueError, match="before capture"):
        DepthObservation([[1.0]], [[True]], 2.0, 1.0, "optical")
    depth = DepthObservation([[1.0, np.nan]], [[True, False]], 1.0, 1.2, "optical")
    observation = MultimodalNavigationObservation(
        1.2, "test-clock", "test-session", np.zeros(LocalObservationEncoder.dimension), depth)
    path = tmp_path / "observation.npz"
    save_observation(path, observation)
    loaded = load_observation(path)
    np.testing.assert_array_equal(loaded.depth.valid_mask, [[True, False]])
    assert loaded.depth.frame_id == "optical"
    assert loaded.depth.age_s(2) == 1.0


def test_invalid_policy_action_fails_closed():
    session = SimpleNamespace(settings={"command_timeout_s": 0.2})
    policy = SimpleNamespace(predict=lambda session, now: [np.nan, 0])
    command = guarded_policy_command(session, policy, None, 1.0)
    assert (command.linear_x_m_s, command.angular_z_rad_s, command.expires_at_s) == (0, 0, 1.2)
    assert session.local_policy_debug["reason"] == "invalid_action"
