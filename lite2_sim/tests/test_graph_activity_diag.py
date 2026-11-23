"""graph_active 解耦后的慢诊断事件：只记录，不影响定位/运动门禁。"""
import time

from host_ui.app.config import Config
from host_ui.app.types import Frame, GridMap
from lite2_sim.onboard.runtime import OnboardNode
from lite2_sim.onboard.transport import ShadowRosTransport


def prepared(tmp_path):
    node = OnboardNode(Config({"map": {"demo": False}}), tmp_path / "tasks.json")
    node.transport = ShadowRosTransport({"limits": node.config.get("limits")},
                                        node._callbacks)
    node.load_map(GridMap(60, 40, .1, (-3., -2., 0.), data=bytes(2400), name="map"))
    now = time.monotonic()
    transport = node.transport
    transport._connected = True
    transport._state_stamp = now
    sensor = dict(valid=True, age_s=0., received_monotonic_s=now)
    transport._data = dict(
        map=dict(age_s=0., source_stamp_s=100., received_monotonic_s=now),
        localization=dict(valid=True, exact_tf=True, x=0., y=0., yaw_deg=0., frame="map",
                          age_s=0., received_monotonic_s=now, map_correction_valid=True,
                          map_correction_age_s=0., graph_active=True,
                          graph_health="active"),
        sensors=dict(lidar=dict(sensor), depth=dict(sensor)),
        execution=dict(received_monotonic_s=now,
                       control=dict(armed=True, mode_confirmed=True),
                       state=dict(received=now, command_received=now, basic=6,
                                  rpy_deg=[0., 0., 0.], joystick=[0., 0., 0.])))
    node._on_frame(Frame("onboard_ros", now, (0., 0., 0.), (0., 0., 0.), basic=6))
    node.last_operator_activity = now
    return node


def test_map_correction_stale_emits_one_warn_and_recovery_info(tmp_path):
    node = prepared(tmp_path)
    node.transport._data["localization"]["map_correction_currently_fresh"] = False
    node.tick()
    node.tick()
    warns = [e for e in node.events.recent(50) if e["code"] == "map_correction_stale"]
    assert len(warns) == 1
    assert warns[0]["level"] == "warn"

    node.transport._data["localization"]["map_correction_currently_fresh"] = True
    node.tick()
    assert any(e["code"] == "map_correction_fresh" for e in node.events.recent(50))
    # 诊断字段绝不改变定位有效性
    assert node.transport.status()["localization"]["valid"] is True


def test_graph_health_stale_emits_one_warn_and_recovery_info(tmp_path):
    node = prepared(tmp_path)
    node.tick()
    assert not any(e["code"] == "graph_activity_stale" for e in node.events.recent(30))

    node.transport._data["localization"]["graph_health"] = "stale"
    node.tick()
    node.tick()
    stale = [e for e in node.events.recent(50) if e["code"] == "graph_activity_stale"]
    assert len(stale) == 1
    assert stale[0]["level"] == "warn"

    node.transport._data["localization"]["graph_health"] = "active"
    node.tick()
    assert any(e["code"] == "graph_activity_recovered" for e in node.events.recent(50))