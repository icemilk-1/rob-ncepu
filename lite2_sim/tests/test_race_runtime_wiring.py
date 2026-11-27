"""RACE 任务接线：任务生命周期、状态机推进、非运动裁判命令。"""
import time

import pytest

from host_ui.app.config import Config
from host_ui.app.types import Frame, GridMap
from test_teb_motion_source import FakeSource

from lite2_sim.onboard.runtime import OnboardNode
from lite2_sim.onboard.transport import ShadowRosTransport


def config():
    return Config({"map": {"demo": False}})


def refresh(node, now=None, pose=(0., 0., 0.)):
    now = time.monotonic() if now is None else now
    x, y, yaw = pose
    transport = node.transport
    transport._connected = True
    transport._state_stamp = now
    sensor = dict(valid=True, age_s=0., received_monotonic_s=now)
    transport._data = dict(
        map=dict(age_s=0., source_stamp_s=100., received_monotonic_s=now),
        localization=dict(valid=True, exact_tf=True, x=x, y=y, yaw_deg=yaw, frame="map",
                          age_s=0., received_monotonic_s=now, map_correction_valid=True,
                          map_correction_age_s=0., graph_active=True),
        sensors=dict(lidar=dict(sensor), depth=dict(sensor)),
        execution=dict(received_monotonic_s=now,
                       control=dict(armed=True, mode_confirmed=True),
                       state=dict(received=now, command_received=now, basic=6,
                                  rpy_deg=[0., 0., 0.], joystick=[0., 0., 0.])))
    node._on_frame(Frame("onboard_ros", now, (x, y, 0.), (0., 0., 0.), basic=6))
    node.last_operator_activity = now


def prepared(tmp_path):
    node = OnboardNode(config(), tmp_path / "tasks.json")
    node.transport = ShadowRosTransport({"limits": node.config.get("limits")},
                                        node._callbacks)
    node.transport.bridge_armed = lambda *args, **kwargs: True
    node.load_map(GridMap(60, 40, .1, (-3., -2., 0.), data=bytes(2400), name="map"))
    refresh(node)
    node.motion_output_enabled = True
    node.external_source = FakeSource()
    node.operator_id = "field-operator"
    return node


def race(command="RACE", task_id="race-one", command_id="race-command", **kwargs):
    payload = dict(command=command, task_id=task_id, command_id=command_id)
    payload.update(kwargs)
    return payload


def test_race_admission_creates_mission_and_snapshot(tmp_path):
    node = prepared(tmp_path)
    response = node.submit_task(race())
    assert response["ok"] and response["state"] == "running"
    assert node.ledger.task("race-one")["kind"] == "RACE"
    snapshot = node.task_snapshot()["race"]
    assert snapshot["task_id"] == "race-one"
    assert snapshot["status"] in ("waiting_for_map", "driving")
    assert node.snapshot()["race"]["task_id"] == "race-one"


def test_race_tick_selects_a_goal_and_does_not_complete_on_arrival(tmp_path):
    node = prepared(tmp_path)
    assert node.submit_task(race())["ok"]
    refresh(node)
    node.tick()
    refresh(node)
    node.tick()
    assert node._race_mission.goal is not None
    assert node.nav.state in ("following", "aligning")
    # 单段到达只推进 segment，不结束任务（GOTO 的 arrived→succeeded 不适用于 RACE）。
    goal = tuple(node._race_mission.goal)
    assert node.external_source.goals
    node.external_source.result = dict(status="STATUS_SUCCEEDED", stamp_monotonic=time.monotonic())
    refresh(node, pose=(goal[0], goal[1], 0.))
    node.tick()
    assert node.ledger.task("race-one")["state"] == "running"
    assert node._race_mission.segment >= 1


def test_race_finish_command_confirms_without_terminal_state(tmp_path):
    node = prepared(tmp_path)
    assert node.submit_task(race())["ok"]
    response = node.submit_task(race("RACE_FINISH", command_id="finish-1"))
    assert response["ok"]
    assert node.ledger.task("race-one")["state"] == "running"
    assert node._race_mission.finish_confirmed is True


def test_race_pause_resume_reuses_the_same_mission(tmp_path):
    node = prepared(tmp_path)
    assert node.submit_task(race())["ok"]
    mission = node._race_mission
    assert node.submit_task(race("PAUSE", command_id="pause-1"))["ok"]
    assert node.ledger.task("race-one")["state"] == "paused"
    assert mission.status == "paused"
    assert node.submit_task(race("RESUME", command_id="resume-1"))["ok"]
    assert node.ledger.task("race-one")["state"] == "running"
    assert node._race_mission is mission
    assert node._race_mission.status != "paused"


def test_race_duplicate_task_id_returns_current_state(tmp_path):
    node = prepared(tmp_path)
    assert node.submit_task(race())["ok"]
    duplicate = node.submit_task(race(command_id="race-command-2"))
    assert duplicate.get("duplicate") is True
    assert node.ledger.task("race-one")["state"] == "running"


def test_race_goal_rejection_uses_public_entry(tmp_path, monkeypatch):
    from host_ui.app.node import ControlNode

    node = prepared(tmp_path)
    assert node.submit_task(race())["ok"]
    monkeypatch.setattr(ControlNode, "set_goal",
                        lambda self, x, y, yaw=None: (False, "planning_rejected_test"))
    refresh(node)
    node.tick()
    assert node._race_mission.failures == 1
    assert node._race_mission.goal is None
    refresh(node)
    node.tick()  # 下一次 tick 转发模块里的 race_goal_rejected 事件
    assert any(event["code"] == "race_goal_rejected"
               for event in node.events.recent(30))


def test_race_paused_task_never_dispatches_goals_or_motion(tmp_path, monkeypatch):
    from host_ui.app.node import ControlNode

    node = prepared(tmp_path)
    assert node.submit_task(race())["ok"]
    calls = []
    monkeypatch.setattr(
        ControlNode, "set_goal",
        lambda self, x, y, yaw=None: (calls.append((x, y)), (True, "spy_ok"))[1])
    refresh(node)
    node.tick()
    assert calls  # running：mission 选目标并下发
    assert node.submit_task(race("PAUSE", command_id="pause-1"))["ok"]
    before = len(calls)
    refresh(node)
    node.tick()
    assert len(calls) == before            # paused：即使地图/定位有效也不下发
    assert node.transport.candidate["linear_m_s"] == 0
    assert node.submit_task(race("RESUME", command_id="resume-1"))["ok"]
    refresh(node)
    node.tick()
    assert len(calls) > before             # RESUME 后恢复选目标


def test_race_ack_is_rejected_without_a_finish_report(tmp_path):
    node = prepared(tmp_path)
    assert node.submit_task(race())["ok"]
    response = node.submit_task(race("RACE_ACK", command_id="ack-early"))
    assert not response["ok"]
    assert node.ledger.task("race-one")["state"] == "running"
    # 已 confirm 但尚未静止/尚未生成回执：仍拒绝
    assert node.submit_task(race("RACE_FINISH", command_id="finish-1"))["ok"]
    response = node.submit_task(race("RACE_ACK", command_id="ack-before-report"))
    assert not response["ok"]
    assert node.ledger.task("race-one")["state"] == "running"
    assert node._race_mission.status != "completed"


def test_race_ack_completes_only_from_finish_pending(tmp_path):
    node = prepared(tmp_path)
    assert node.submit_task(race())["ok"]
    assert node.submit_task(race("RACE_FINISH", command_id="finish-1"))["ok"]
    # 连续三拍静止帧后，状态机生成 finish_report 并进入 finish_pending
    for _ in range(3):
        refresh(node)
        node.tick()
    assert node._race_mission.status == "finish_pending"
    assert node._race_mission.finish_report
    response = node.submit_task(race("RACE_ACK", command_id="ack-1"))
    assert response["ok"] and response["state"] == "succeeded"
    assert node.ledger.task("race-one")["state"] == "succeeded"
    assert node._race_mission.status == "completed"


def test_race_cancel_stops_and_cancels_mission(tmp_path):
    node = prepared(tmp_path)
    assert node.submit_task(race())["ok"]
    assert node.submit_task(race("CANCEL", command_id="cancel-1"))["ok"]
    assert node.ledger.task("race-one")["state"] == "cancelled"
    assert node._race_mission.status == "cancelled"