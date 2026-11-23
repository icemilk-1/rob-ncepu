"""Nav2 速度出口与 onboard runtime 的集成：GOTO 下发、建议接管、过期暂停。"""
import time

import pytest

from host_ui.app.config import Config
from host_ui.app.types import Frame, GridMap
from lite2_sim.onboard.runtime import OnboardNode
from lite2_sim.onboard.transport import ShadowRosTransport


class FakeSource:
    def __init__(self):
        self.goals = []
        self.cancels = 0
        self.fresh = True
        self.command = {"linear": 0.4, "angular": 0.05}
        self.result = None
        self.notes = []
        self.fresh_s = 0.2
        self.stale_s = 0.3
        self.active = None
        self.ensure_calls = 0
        self.discards = 0

    def send_goal(self, x, y, yaw=None):
        self.goals.append((float(x), float(y), yaw))
        return True

    def cancel(self):
        self.cancels += 1
        return True

    def poll(self):
        return dict(self.command) if self.fresh else None

    def take_result(self):
        result, self.result = self.result, None
        return result

    def take_actionable_result(self, max_age_s):
        """Mimic the adapter's own age gate (same clock domain)."""
        result, self.result = self.result, None
        if not result:
            return None
        stamp = result.get("stamp_monotonic")
        if not isinstance(stamp, (int, float)):
            return None
        if time.monotonic() - float(stamp) > float(max_age_s):
            return None
        return result

    def discard_result(self):
        self.discards += 1
        self.result = None

    def take_notes(self):
        notes, self.notes = self.notes, []
        return notes

    def set_active(self, active):
        self.active = bool(active)

    def ensure_connected(self):
        self.ensure_calls += 1
        return True

    def status(self):
        return {"enabled": True, "fake": True, "fresh": self.fresh}

    def close(self):
        pass


def config(motion_source="nav2"):
    return Config({"map": {"demo": False},
                   "explore": {"exploration_controller": "sim_ported"},
                   "nav": {"motion_source": motion_source},
                   "nav2_motion": {"enabled": True, "socket_path": "/tmp/nav2.sock"}})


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


def command(kind="GOTO", task_id="task-one", command_id="command-one", **kwargs):
    result = dict(command=kind, task_id=task_id, command_id=command_id)
    if kind == "GOTO":
        result.update(x=1., y=0.)
    result.update(kwargs)
    return result


def prepared(tmp_path, motion_source="nav2"):
    node = OnboardNode(config(motion_source), tmp_path / "tasks.json")
    node.transport = ShadowRosTransport({"limits": node.config.get("limits")}, node._callbacks)
    node.transport.bridge_armed = lambda *args, **kwargs: True
    node.load_map(GridMap(60, 40, .1, (-3., -2., 0.), data=bytes(2400), name="map"))
    refresh(node)
    node.motion_output_enabled = True
    node.operator_id = "field-operator"
    node.nav2_source = FakeSource()
    return node


def test_goto_forwards_goal_to_nav2_source(tmp_path):
    node = prepared(tmp_path)
    assert node.submit_task(command(x=1.0))["ok"]
    assert node.nav2_source.goals
    goal = node.nav2_source.goals[0]
    assert goal[0] == pytest.approx(1.0) and goal[1] == pytest.approx(0.0)


def test_tick_uses_nav2_suggestion_when_fresh(tmp_path):
    node = prepared(tmp_path)
    assert node.submit_task(command(x=1.0))["ok"]
    assert node.ledger.task()["state"] == "running"
    refresh(node)
    node.tick()
    decision = node.safety.last_decision
    assert decision.source == "nav"
    assert 0.0 < decision.linear_m_s <= 0.4 + 1e-6


def test_stale_suggestion_pauses_task_on_next_tick(tmp_path):
    node = prepared(tmp_path)
    assert node.submit_task(command(x=1.0))["ok"]
    node.nav2_source.fresh = False
    refresh(node)
    node.tick()          # 本轮发现建议过期：回零并打标
    refresh(node)
    node.tick()          # 下一轮 fault 生效：暂停任务
    task = node.ledger.task("task-one")
    assert task["state"] == "paused"
    assert task["result"] == "nav2_suggestion_stale"
    assert node.nav2_source.cancels >= 1


def test_nav2_transport_note_becomes_warn_event(tmp_path):
    node = prepared(tmp_path)
    assert node.submit_task(command(x=1.0))["ok"]
    node.nav2_source.notes = [{"source": "transport", "status": "relay_closed"}]
    refresh(node)
    node.tick()
    recent = node.events.recent(30)
    assert any(event["code"] == "nav2_transport_event" for event in recent)


def test_nav2_result_note_becomes_info_event(tmp_path):
    node = prepared(tmp_path)
    assert node.submit_task(command(x=1.0))["ok"]
    node.nav2_source.notes = [{"status": "STATUS_ABORTED"}]
    refresh(node)
    node.tick()
    recent = node.events.recent(30)
    assert any(event["code"] == "nav2_result_status" for event in recent)
    assert node.ledger.task("task-one")["state"] == "running"


def test_fault_guard_does_not_consume_nav2_result(tmp_path):
    node = prepared(tmp_path)
    assert node.submit_task(command(x=1.0))["ok"]
    node.nav2_source.result = {"status": "goal_rejected",
                               "stamp_monotonic": time.monotonic()}
    refresh(node)
    # 守卫式调用（观察前置条件）不得抽干结果
    assert node._fault(time.monotonic()) == ""
    node.tick()  # 主 tick 才消费并暂停
    task = node.ledger.task("task-one")
    assert task["state"] == "paused"
    assert task["result"] == "nav2_goal_rejected"


def test_repeated_halt_of_same_fault_keeps_late_nav2_result(tmp_path):
    """A persistent fault re-enters _halt every tick (live bridge lease).

    Repeating cancel+discard there dropped a late Nav2 result before the fault
    cleared, which made `nav2_result_expired` unreachable in the field.
    """
    node = prepared(tmp_path)
    assert node.submit_task(command(x=1.0))["ok"]
    refresh(node)
    node._halt("operator_link_timeout", "paused")   # first halt: cancel + discard
    node.nav2_source.result = {"status": "goal_rejected",
                               "stamp_monotonic": time.monotonic()}
    cancels, discards = node.nav2_source.cancels, node.nav2_source.discards
    node._halt("operator_link_timeout", "paused")   # same fault, already paused
    assert node.nav2_source.result is not None
    assert node.nav2_source.cancels == cancels
    assert node.nav2_source.discards == discards
    node._halt("task_cancelled", "cancelled")       # new reason still cleans up
    assert node.nav2_source.result is None
    assert node.nav2_source.cancels > cancels


def test_result_without_stamp_is_ignored(tmp_path):
    node = prepared(tmp_path)
    assert node.submit_task(command(x=1.0))["ok"]
    node.nav2_source.result = {"status": "goal_rejected"}
    refresh(node)
    node.tick()
    assert node.ledger.task("task-one")["state"] == "running"


def test_stale_result_is_ignored(tmp_path):
    node = prepared(tmp_path)
    assert node.submit_task(command(x=1.0))["ok"]
    node.nav2_source.result = {"status": "goal_rejected",
                               "stamp_monotonic": time.monotonic() - 10.0}
    refresh(node)
    node.tick()
    assert node.ledger.task("task-one")["state"] == "running"


def test_new_goal_discards_pending_result(tmp_path):
    node = prepared(tmp_path)
    node.nav2_source.result = {"status": "goal_rejected",
                               "stamp_monotonic": time.monotonic()}
    assert node.submit_task(command(x=1.0))["ok"]
    refresh(node)
    node.tick()
    assert node.ledger.task("task-one")["state"] == "running"


def test_nav2_goal_rejection_pauses_task(tmp_path):
    node = prepared(tmp_path)
    assert node.submit_task(command(x=1.0))["ok"]
    node.nav2_source.result = {"status": "goal_rejected",
                               "stamp_monotonic": time.monotonic()}
    refresh(node)
    node.tick()
    task = node.ledger.task("task-one")
    assert task["state"] == "paused"
    assert task["result"] == "nav2_goal_rejected"


def test_waiting_for_first_frame_does_not_pause(tmp_path):
    node = prepared(tmp_path)
    assert node.submit_task(command(x=1.0))["ok"]
    node.nav2_source.command = {"linear": 0.0, "angular": 0.0, "waiting": True}
    refresh(node)
    node.tick()
    assert node.ledger.task("task-one")["state"] == "running"
    assert node.safety.last_decision.linear_m_s == 0.0


def test_tick_reconnects_adapter_even_when_task_paused(tmp_path):
    node = prepared(tmp_path)
    assert node.submit_task(command(x=1.0))["ok"]
    node.nav2_source.fresh = False
    refresh(node)
    node.tick()
    refresh(node)
    node.tick()  # stale → 暂停
    assert node.ledger.task("task-one")["state"] == "paused"
    calls = node.nav2_source.ensure_calls
    refresh(node)
    node.tick()  # 暂停后仍每拍尝试重连（适配器内部 1 s 节流）
    assert node.nav2_source.ensure_calls > calls
    assert node.nav2_source.active is False


def test_custom_motion_source_ignores_nav2_source(tmp_path):
    node = prepared(tmp_path, motion_source="custom")
    assert node.submit_task(command(x=1.0))["ok"]
    assert not node.nav2_source.goals