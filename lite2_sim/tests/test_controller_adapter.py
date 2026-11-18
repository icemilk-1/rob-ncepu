"""Boundary checks for the shared sampling/PPO observation protocol."""
import sys
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "controllers/sensor_capture"))
from navigation_core.controller_adapter import SessionControllerAdapter
from navigation_core.contracts import NavigationDecisionObservation, NavigationObservation, VelocityCommand


def test_missing_and_stale_sensor_input_never_reaches_policy():
    session = SimpleNamespace(settings={"command_timeout_s": .3, "observation_timeout_s": .36})
    class Policy:
        def prepare(self, *args):
            raise AssertionError("invalid input reached policy")
    controller = SessionControllerAdapter(session, "ppo", Policy())
    fields = dict(timestamp_s=2, clock_id="record", session_id="one",
                  pose_map=(0, 0, 0), map_frame_id="map", path_frame_id="map",
                  path=((0, 0), (1, 0)), map_grid=object())
    result = controller.step(NavigationDecisionObservation(**fields))
    assert result.reason == "missing_lidar" and result.command.is_zero
    fields["lidar"] = NavigationObservation(1, "lidar", [], True, "test")
    result = controller.step(NavigationDecisionObservation(**fields))
    assert result.reason == "stale_observation" and result.command.is_zero


def test_sampling_consumes_recorded_pose_path_map_and_time():
    session = SimpleNamespace(settings={"command_timeout_s": .3, "observation_timeout_s": .36},
                              plan=SimpleNamespace(path=[]), local_rollout_debug={})
    preferred = VelocityCommand(.1, .2, 2, 2.3)
    def rollout(command, now):
        assert session.pose == [1, 2, .3]
        assert session.plan.path == [(1., 2.), (3., 4.)]
        assert now == 2 and command is preferred
        return preferred
    session._local_rollout = rollout
    observation = NavigationDecisionObservation(
        2, "record", "one", pose_map=(1, 2, .3), map_frame_id="map",
        path_frame_id="map", path=((1, 2), (3, 4)), map_grid=object(),
        lidar=NavigationObservation(2, "lidar", [], True, "test"),
        metadata={"preferred_command": preferred})
    result = SessionControllerAdapter(session, "local_sampling").step(observation)
    assert result.command is preferred and result.status == "suggested"
