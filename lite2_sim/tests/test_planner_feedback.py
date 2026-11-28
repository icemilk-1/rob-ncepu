"""阶段 5 反馈块（planner_feedback）：字段齐全、状态派生、同一时钟域。

只做只读派生断言；状态不得反过来影响任何门禁。
"""
import time

from host_ui.app.config import Config
from host_ui.app.types import Frame, GridMap
from test_teb_motion_source import FakeSource

from lite2_sim.onboard.runtime import OnboardNode
from lite2_sim.onboard.transport import ShadowRosTransport

FIELDS = {
    "command_id", "task_id", "source", "suggestion_source",
    "created_monotonic_s", "expires_monotonic_s",
    "requested_linear_m_s", "requested_angular_rad_s",
    "sent_linear_m_s", "sent_angular_rad_s",
    "measured_linear_m_s", "measured_angular_rad_s",
    "stop_confirmed", "zero_reason", "state", "fault",
}



def config(motion_source="custom"):
    return Config({"map": {"demo": False},
                   "explore": {"exploration_controller": "sim_ported"},
                   "nav": {"motion_source": motion_source},
                   "teb_motion": {"enabled": True, "socket_path": "/tmp/teb-test.sock"}})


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


def prepared(tmp_path, motion_source="custom"):
    node = OnboardNode(config(motion_source), tmp_path / "tasks.json")
    node.transport = ShadowRosTransport({"limits": node.config.get("limits")}, node._callbacks)
    node.transport.bridge_armed = lambda *args, **kwargs: True
    node.load_map(GridMap(60, 40, .1, (-3., -2., 0.), data=bytes(2400), name="map"))
    refresh(node)
    node.motion_output_enabled = True
    node.external_source = FakeSource()
    node.operator_id = "field-operator"
    return node


def test_feedback_block_has_all_fields_and_idle_state(tmp_path):
    node = prepared(tmp_path)
    feedback = node.snapshot()["planner_feedback"]
    assert FIELDS <= set(feedback)
    assert feedback["state"] == "IDLE"
    assert feedback["suggestion_source"] == "teb"
    assert feedback["stop_confirmed"] is False
    # Frame 没有角速度分量；不得把 velocity_body[1]（横移）当 yaw rate。
    assert feedback["measured_angular_rad_s"] is None


def test_feedback_running_state_and_requested_values(tmp_path):
    node = prepared(tmp_path)
    assert node.submit_task(dict(command="GOTO", task_id="t1", command_id="c1",
                                 x=0.5, y=0.0))["ok"]
    refresh(node)
    node.tick()
    feedback = node.snapshot()["planner_feedback"]
    assert feedback["state"] == "RUNNING"
    assert feedback["task_id"] == "t1"
    assert feedback["command_id"] == "c1"
    assert feedback["requested_linear_m_s"] is not None


def test_feedback_reports_teb_blocked_fault_while_stopping(tmp_path):
    node = prepared(tmp_path, motion_source="teb")
    node.external_source = FakeSource()
    assert node.submit_task(dict(command="GOTO", task_id="t2", command_id="c2",
                                 x=0.5, y=0.0))["ok"]
    node.external_source.fresh = False
    refresh(node)
    node.tick()
    refresh(node)
    node.tick()
    feedback = node.snapshot()["planner_feedback"]
    assert feedback["fault"] == "teb_suggestion_stale"
    # 影子传输没有桥侧停车回执（stop_id 为空），因此直接呈现 TEB_BLOCKED；
    # 有真实桥时 STOPPING/STOP_CONFIRMED 的优先级更高。
    assert feedback["state"] == "TEB_BLOCKED"
    assert feedback["stop_confirmed"] is False


def test_motion_state_event_emitted_on_transition(tmp_path):
    node = prepared(tmp_path)
    refresh(node)
    node.tick()
    assert node._last_motion_state == "IDLE"
    assert node.submit_task(dict(command="GOTO", task_id="t3", command_id="c3",
                                 x=0.5, y=0.0))["ok"]
    refresh(node)
    node.tick()
    codes = [event["code"] for event in node.events.recent(50)]
    assert "motion_state" in codes
    assert node._last_motion_state == "RUNNING"


def test_feedback_reports_result_grace_fields(tmp_path):
    """teb 反馈块暴露只读的完成宽限字段（result_pending/剩余宽限/cmd_vel 年龄）。"""
    node = prepared(tmp_path)
    node.external_source.status_data = dict(
        result_pending=True, result_grace_remaining_s=0.4,
        last_status=dict(state="STATUS_SUCCEEDED", cmd_frames=2,
                         cmd_vel_age_s=0.12))
    teb = node.snapshot()["planner_feedback"]["teb"]
    assert teb["result_pending"] is True
    assert teb["result_grace_remaining_s"] == 0.4
    assert teb["adapter"]["cmd_vel_age_s"] == 0.12
    assert teb["adapter"]["state"] == "STATUS_SUCCEEDED"
