import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "controllers" / "sensor_capture"))
from navigation_core.pure_pursuit import lookahead_target, tracking_command
from navigation_core.contracts import NavigationDecisionObservation
from navigation_core.pure_pursuit import PurePursuitController
from navigation_core.pure_pursuit import final_heading_command


def test_shared_lookahead_moves_along_polyline_and_clamps_to_end():
    path = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0)]
    assert lookahead_target(path, 0.5) == (0.5, 0.0)
    assert lookahead_target(path, 1.5) == (1.0, 0.5)
    assert lookahead_target(path, 5.0) == (1.0, 1.0)
    target = lookahead_target(path, 0.5, (0.7, 0.2))
    assert math.isclose(target[0], 1.0) and math.isclose(target[1], 0.2)


def test_shared_tracking_command_matches_host_speed_law():
    speed, yaw_rate, error = tracking_command((0.0, 0.0, 0.0), (1.0, 0.0),
                                               0.2, 0.6, 1.0, 0.1)
    assert math.isclose(speed, 0.2)
    assert math.isclose(yaw_rate, 0.0)
    assert math.isclose(error, 0.0)


def test_shared_tracking_command_turns_in_place_for_large_error():
    speed, yaw_rate, error = tracking_command((0.0, 0.0, 0.0), (-1.0, 0.0),
                                               0.2, 0.6, 1.0, 0.1)
    assert speed == 0.0
    assert math.isclose(yaw_rate, -0.6)
    assert math.isclose(error, -math.pi)


def test_navigation_decision_contract_keeps_optional_inputs_missing():
    observation = NavigationDecisionObservation(
        12.0, "simulation", "session-a", pose_map=(1.0, 2.0, 0.5),
        map_frame_id="map", map_version="map-v1", lidar=None, depth=None,
    )
    assert observation.pose_map == (1.0, 2.0, 0.5)
    assert observation.lidar is None and observation.depth is None
    assert observation.pose_odom is None
    assert observation.map_origin is None
    assert observation.map_resolution_m is None
    assert observation.pose_map_timestamp_s is None


def test_navigation_decision_contract_preserves_rotated_map_and_transform_timestamps():
    observation = NavigationDecisionObservation(
        12.0, "ros1", "session-b", pose_map=(1.0, 2.0, 0.5), map_frame_id="map",
        pose_map_timestamp_s=11.9, pose_map_valid=True,
        map_to_odom=(0.1, -0.2, math.pi / 2), map_to_odom_timestamp_s=11.8,
        map_to_odom_valid=True, map_resolution_m=0.05,
        map_origin=(-3.0, 4.0, math.pi / 4), map_content_sha256="abc",
        path_version="path-7", lidar_timestamp_s=11.7,
    )
    assert observation.map_origin == (-3.0, 4.0, math.pi / 4)
    assert observation.map_to_odom_timestamp_s == 11.8
    assert observation.path_version == "path-7"


def test_pure_pursuit_step_returns_velocity_suggestion_without_execution():
    observation = NavigationDecisionObservation(
        12.0, "simulation", "session-a", pose_map=(0.0, 0.0, 0.0),
        map_frame_id="map", path=((0.0, 0.0), (1.0, 0.0)),
        path_frame_id="map", goal=(1.0, 0.0),
    )
    controller = PurePursuitController({"max_speed_m_s": 0.2})

    output = controller.step(observation)

    assert output.status == "suggested"
    assert output.command.source == "pure_pursuit"
    assert math.isclose(output.command.linear_x_m_s, 0.2)
    assert output.command.angular_z_rad_s == 0.0


def test_shared_velocity_matches_host_law_with_turn_coupling():
    """The shared law keeps the host speed law, then couples speed to turn demand.

    A quadruped that keeps full forward speed while yaw is saturated drifts
    sideways; the coupling is part of the shared contract, not an adapter
    detail, so fix this expectation when the gain changes.
    """
    for yaw in (-179.0, -50.0, -5.0, 0.0, 20.0, 150.0):
        for distance in (0.2, 1.0):
            error = math.radians((0.0 - yaw + 180.0) % 360.0 - 180.0)
            if abs(error) > 0.9:
                expected = (0.0, max(-0.6, min(0.6, error * 1.5)))
            else:
                speed = 0.18 * max(0.25, math.cos(error))
                if distance < 0.30:
                    speed = min(speed, max(0.04, 0.18 * 0.4))
                angular = max(-0.6, min(0.6, error * 2.2))
                turn_ratio = min(1.0, abs(angular) / 0.6)
                speed *= max(0.35, 1.0 - 0.55 * turn_ratio)
                expected = (speed, angular)
            actual = tracking_command((0, 0, math.radians(yaw)), (1, 0),
                                      0.18, 0.6, distance, 0.15)
            assert max(abs(a - b) for a, b in zip(actual[:2], expected)) < 1e-8


def test_step_rejects_stale_invalid_and_empty_inputs_and_switches_sessions():
    controller = PurePursuitController({})
    base = dict(timestamp_s=12, clock_id="record", session_id="a",
                pose_map=(0, 0, 0), map_frame_id="map", path_frame_id="map",
                path=((0, 0), (1, 0)))
    for fields, status in (({"pose_map_valid": False}, "invalid_pose"),
                           ({"pose_map_timestamp_s": 10}, "stale_observation"),
                           ({"path": ()}, "insufficient_path")):
        result = controller.step(NavigationDecisionObservation(**dict(base, **fields)))
        assert result.status == status and result.command.is_zero
    first = controller.step(NavigationDecisionObservation(**dict(base, map_version="one")))
    second = controller.step(NavigationDecisionObservation(**dict(base, session_id="b", map_version="two")))
    assert first.command.linear_x_m_s == second.command.linear_x_m_s
    assert second.debug["map_version"] == "two"
