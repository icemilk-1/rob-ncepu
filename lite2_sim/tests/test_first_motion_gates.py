"""首动门禁：GOTO 直线距离上限、电量下限、行进中里程预算。

只验证"加法"行为：profile 关闭时既有路径完全不变；开启时新增的拒绝
与暂停都走既有的账本/停车路径，不新增第二套停车逻辑。
"""
import time

import pytest

from host_ui.app.config import Config
from host_ui.app.types import Frame, GridMap
from lite2_sim.onboard.runtime import OnboardNode
from lite2_sim.onboard.transport import ShadowRosTransport

PROFILE = dict(enabled=True, max_forward_m_s=0.10, max_yaw_rad_s=0.30,
               max_goto_distance_m=2.0, min_battery_percent=25.0, max_travel_m=2.5)


def config(profile=None):
    options = {"map": {"demo": False}, "explore": {"exploration_controller": "sim_ported"}}
    if profile is not None:
        options["first_motion"] = dict(profile)
    return Config(options)


def refresh(node, now=None, battery=None, x=0.0):
    now = time.monotonic() if now is None else now
    transport = node.transport
    transport._connected = True
    transport._state_stamp = now
    sensor = dict(valid=True, age_s=0., received_monotonic_s=now)
    transport._data = dict(map=dict(age_s=0., source_stamp_s=100., received_monotonic_s=now),
        localization=dict(valid=True, exact_tf=True, x=x, y=0., yaw_deg=0., frame="map",
            age_s=0., received_monotonic_s=now, map_correction_valid=True,
            map_correction_age_s=0., graph_active=True),
        sensors=dict(lidar=dict(sensor), depth=dict(sensor)),
        execution=dict(received_monotonic_s=now, control=dict(armed=True, mode_confirmed=True),
            state=dict(received=now, command_received=now, basic=6, rpy_deg=[0., 0., 0.],
                       joystick=[0., 0., 0.])))
    raw = {} if battery is None else {"battery_percent": battery}
    node._on_frame(Frame("onboard_ros", now, (x, 0., 0.), (0., 0., 0.), basic=6, raw=raw))
    node.last_operator_activity = now


def prepared(tmp_path, profile=PROFILE, battery=86.0):
    node = OnboardNode(config(profile), tmp_path / "tasks.json")
    node.transport = ShadowRosTransport({"limits": node.config.get("limits")}, node._callbacks)
    node.load_map(GridMap(60, 40, .1, (-3., -2., 0.), data=bytes(2400), name="map"))
    refresh(node, battery=battery)
    return node


def command(kind="GOTO", task_id="task-one", command_id="command-one", **kwargs):
    result = dict(command=kind, task_id=task_id, command_id=command_id)
    if kind == "GOTO":
        result.update(x=1., y=0.)
    result.update(kwargs)
    return result


def test_goto_beyond_cap_rejected_and_recorded_in_ledger(tmp_path):
    node = prepared(tmp_path)
    response = node.submit_task(command(x=2.5))
    assert response["ok"] is False
    assert response["message"] == "first_motion_distance_cap"
    assert response["state"] == "rejected"
    assert "超过首次运动上限" in response["detail"]
    task = node.ledger.task("task-one")
    assert task["state"] == "rejected"
    assert task["result"] == "first_motion_distance_cap"


def test_goto_within_cap_accepted(tmp_path):
    node = prepared(tmp_path)
    assert node.submit_task(command(x=1.0))["ok"]


def test_resume_rechecks_distance_cap(tmp_path):
    node = prepared(tmp_path)
    assert node.submit_task(command(x=1.0))["ok"]
    assert node.submit_task(command("PAUSE", command_id="pause-one"))["ok"]
    refresh(node, battery=86.0, x=-2.0)
    response = node.submit_task(command("RESUME", command_id="resume-one"))
    assert response["ok"] is False
    assert response["message"] == "first_motion_distance_cap"
    assert response["state"] == "paused"
    assert node.ledger.task("task-one")["state"] == "paused"


def test_low_battery_rejects_goto(tmp_path):
    node = prepared(tmp_path, battery=12.0)
    response = node.submit_task(command(x=1.0))
    assert response["message"] == "first_motion_battery_low"
    assert "低于首次运动下限" in response["detail"]


def test_unknown_battery_fails_closed(tmp_path):
    node = prepared(tmp_path)
    refresh(node)
    response = node.submit_task(command(x=1.0))
    assert response["message"] == "first_motion_battery_unknown"


def test_inflight_battery_drop_pauses_and_zeroes(tmp_path):
    node = prepared(tmp_path)
    assert node.submit_task(command(x=1.0))["ok"]
    node.motion_output_enabled = True
    node.operator_id = "field-operator"
    refresh(node, battery=10.0)
    node.tick()
    task = node.ledger.task("task-one")
    assert task["state"] == "paused"
    assert task["result"] == "first_motion_battery_low"
    assert node.last_stop["reason"] == "first_motion_battery_low"
    assert node.last_stop["candidate_zero"] is True


def test_inflight_travel_budget_pauses_task(tmp_path):
    node = prepared(tmp_path)
    assert node.submit_task(command(x=1.0))["ok"]
    node.motion_output_enabled = True
    node.operator_id = "field-operator"
    refresh(node, battery=86.0)
    node.trail.reset()
    node.trail.update(0., 0.)
    node.trail.update(0., 1.2)
    node.trail.update(0., 2.8)
    node.tick()
    task = node.ledger.task("task-one")
    assert task["state"] == "paused"
    assert task["result"] == "first_motion_distance_exceeded"
    assert "累计行驶" in node.last_stop["reason_text"]


def test_disabled_profile_keeps_existing_behaviour(tmp_path):
    node = prepared(tmp_path, profile=dict(PROFILE, enabled=False))
    assert node.submit_task(command(x=2.5))["ok"]


def test_rejected_command_replays_idempotently(tmp_path):
    node = prepared(tmp_path)
    first = node.submit_task(command(x=2.5, command_id="cmd-cap"))
    second = node.submit_task(command(x=2.5, command_id="cmd-cap"))
    assert first["message"] == second["message"] == "first_motion_distance_cap"
    assert second.get("duplicate") is True