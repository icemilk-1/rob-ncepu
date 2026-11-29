import time

import pytest

from host_ui.app.config import Config
from host_ui.app.types import UNKNOWN, Frame, GridMap
from test_teb_motion_source import FakeSource

from lite2_sim.onboard.runtime import OnboardNode
from lite2_sim.onboard.transport import ShadowRosTransport


def config(motion_source, allow_unknown=True):
    return Config({"map": {"demo": False},
                   "explore": {"exploration_controller": "sim_ported"},
                   "nav": {"motion_source": motion_source,
                           "allow_unknown": allow_unknown,
                           "goal_snap_radius_m": 0.0},
                   "teb_motion": {"enabled": True, "socket_path": "/tmp/teb-test.sock"}})


def grid_with_unknown_at_goal():
    # 60x40 @0.1 m, origin (-3,-2): goal (1.0, 0.0) -> cell (40, 20)
    data = bytearray(60 * 40)
    data[20 * 60 + 40] = UNKNOWN & 0xFF
    return GridMap(60, 40, .1, (-3., -2., 0.), data=bytes(data), name="map")


def refresh(node, now=None):
    now = time.monotonic() if now is None else now
    transport = node.transport
    transport._connected = True
    transport._state_stamp = now
    sensor = dict(valid=True, age_s=0., received_monotonic_s=now)
    transport._data = dict(map=dict(age_s=0., source_stamp_s=100., received_monotonic_s=now),
        localization=dict(valid=True, exact_tf=True, x=0., y=0., yaw_deg=0., frame="map",
            age_s=0., received_monotonic_s=now, map_correction_valid=True,
            map_correction_age_s=0., graph_active=True),
        sensors=dict(lidar=dict(sensor), depth=dict(sensor)),
        execution=dict(received_monotonic_s=now, control=dict(armed=True, mode_confirmed=True),
            state=dict(received=now, command_received=now, basic=6, rpy_deg=[0., 0., 0.],
                       joystick=[0., 0., 0.])))
    node._on_frame(Frame("onboard_ros", now, (0., 0., 0.), (0., 0., 0.), basic=6))
    node.last_operator_activity = now


def prepared(tmp_path, **kwargs):
    node = OnboardNode(config(**kwargs), tmp_path / "tasks.json")
    node.transport = ShadowRosTransport({"limits": node.config.get("limits")}, node._callbacks)
    node.transport.bridge_armed = lambda *args, **kwargs: True
    node.load_map(grid_with_unknown_at_goal())
    refresh(node)
    node.motion_output_enabled = True
    node.external_source = FakeSource()
    node.operator_id = "field-operator"
    return node


def goto(x=1.0):
    return dict(command="GOTO", task_id="task-free", command_id="cmd-free", x=x, y=0.)


def test_teb_rejects_goal_in_unknown_cell(tmp_path):
    node = prepared(tmp_path, motion_source="teb", allow_unknown=True)
    response = node.submit_task(goto())
    assert response["ok"] is False
    assert any(e["code"] == "nav_admission_rejected" for e in node.events.recent(20))


def test_teb_overrides_legacy_allow_unknown(tmp_path):
    node = prepared(tmp_path, motion_source="teb", allow_unknown=True)
    assert node._navigation_config()["allow_unknown"] is False
    explorer = OnboardNode._explorer_config(node.config)
    assert explorer["allow_unknown"] is False


def test_legacy_custom_setting_cannot_bypass_teb_goal_admission(tmp_path):
    node = prepared(tmp_path, motion_source="custom", allow_unknown=True)
    assert node.config.get("nav.motion_source") is None
    assert node._navigation_config()["allow_unknown"] is False
    assert OnboardNode._explorer_config(node.config)["allow_unknown"] is False


def test_teb_known_free_can_be_disabled_explicitly(tmp_path):
    node = prepared(tmp_path, motion_source="teb", allow_unknown=True)
    node.config.set("nav.teb_requires_known_free", False)
    assert node._navigation_config()["allow_unknown"] is True


@pytest.mark.parametrize("explicit, expected", [(None, 180.0), (0.0, 0.0)])
def test_rear_goal_heading_sent_to_teb(tmp_path, explicit, expected):
    import math

    node = prepared(tmp_path, motion_source="teb")
    goal = goto(-1.0)
    if explicit is not None:
        goal["yaw_deg"] = explicit
    assert node.submit_task(goal)["ok"]
    x, y, turn_yaw = node.external_source.goals[-1]
    assert (x, y) == pytest.approx((0., 0.))
    assert abs(math.degrees(turn_yaw)) == pytest.approx(180.)
    node.external_source.result = dict(status="STATUS_SUCCEEDED",
        goal_id=node._planner_goal_id, stamp_monotonic=time.monotonic())
    assert node._external_result_fault() == ""
    x, y, yaw = node.external_source.goals[-1]
    assert (x, y) == pytest.approx((-1., 0.))
    assert abs(math.degrees(yaw)) == pytest.approx(expected)
