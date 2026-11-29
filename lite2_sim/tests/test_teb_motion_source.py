"""TEB 速度建议来源（motion_source=teb）与 onboard runtime 的集成。

建议通道使用 PlannerSuggestion 协议，但配置键、故障码和事件前缀必须是
teb，避免把 TEB 现场证据记到其他轨道名下。
"""
import math
import threading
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
        self.status_data = {}

    def send_goal(self, x, y, yaw=None, *, goal_id=None):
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
        payload = {"enabled": True, "fake": True, "fresh": self.fresh, "connected": True}
        payload.update(self.status_data)
        return payload

    def close(self):
        pass


def config(motion_source="teb", enabled=True, socket_path="/dev/shm/airace-teb.sock",
           exploration_controller="sim_ported"):
    return Config({"map": {"demo": False},
                   "explore": {"exploration_controller": exploration_controller},
                   "nav": {"motion_source": motion_source},
                   "teb_motion": {"enabled": enabled, "socket_path": socket_path}})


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


def goto(x=1.0):
    return dict(command="GOTO", task_id="task-teb", command_id="command-teb", x=x, y=0.)


def prepared(tmp_path, **kwargs):
    node = OnboardNode(config(**kwargs), tmp_path / "tasks.json")
    node.transport = ShadowRosTransport({"limits": node.config.get("limits")}, node._callbacks)
    node.transport.bridge_armed = lambda *args, **kwargs: True
    node.load_map(GridMap(60, 40, .1, (-3., -2., 0.), data=bytes(2400), name="map"))
    refresh(node)
    node.motion_output_enabled = True
    node.operator_id = "field-operator"
    node.external_source = FakeSource()
    return node


def test_clear_live_map_requires_idle_and_invalidates_online_map(tmp_path, monkeypatch):
    node = prepared(tmp_path)
    calls = []

    def reset(args, **kwargs):
        calls.append(args)
        assert kwargs["timeout"] == 20
        faults = []

        def probe():
            with node._mission_lock:
                faults.append(node._preflight_fault())

        worker = threading.Thread(target=probe)
        worker.start()
        worker.join(timeout=1)
        assert faults == ["map_clear_pending"]

    monkeypatch.setattr("lite2_sim.onboard.runtime.subprocess.run", reset)
    monkeypatch.setattr(node, "_map_clear_stationary", lambda: True)
    node.transport.owns_control = lambda: True
    assert node.clear_live_map() == (False, "请先解除使能")
    assert node.map is not None and not calls

    node.transport.owns_control = lambda: False
    node.last_stop = {"stop_id": "disarm", "sdk_stop_confirmed": False}
    session = node._map_session
    now = time.monotonic()
    monkeypatch.setattr("lite2_sim.onboard.runtime.time.monotonic", lambda: now)
    old_map = node.map
    old_map.received_monotonic_s = now - 1.
    old_map.source_age_s = 0.
    assert node.clear_live_map()[0] is True
    assert not node._map_clear_pending
    assert len(calls) == 1 and "/octomap_server/reset" in calls[0][-1]
    assert node.map is None and node._map_session == session + 1
    node._on_map(old_map)
    assert node.map is None
    old_map.received_monotonic_s = now + 1.
    old_map.source_age_s = 10.
    node._on_map(old_map)
    assert node.map is None
    fresh_map = GridMap(10, 10, .1, (0., 0., 0.), data=bytes(100), name="map")
    fresh_map.received_monotonic_s = now + 1.
    fresh_map.source_age_s = 0.
    node._on_map(fresh_map)
    assert node.map is fresh_map and fresh_map.session_id == session + 1


@pytest.mark.parametrize(("armed", "vx", "fresh", "expected"), [
    (False, .015, True, True),
    (False, .039, True, True),
    (False, .05, True, False),
    (False, .015, False, False),
    (True, .015, True, False),
])
@pytest.mark.parametrize(("basic", "drift"), [(6, 0), (1, 0), (1, .04)])
def test_map_clear_stationarity_uses_current_disarmed_planar_feedback(
        tmp_path, monkeypatch, armed, vx, fresh, expected, basic, drift):
    node = prepared(tmp_path)
    now = 100.

    def advance(seconds):
        nonlocal now
        now += seconds

    def link_status():
        # A feedback update may arrive during the status read.
        advance(.001)
        stamp = now if fresh else 99.
        return {"execution": {"control": {"armed": armed}, "state": {
            "received": stamp, "command_received": stamp,
            "basic": basic, "position": [(now - 100.) * drift, 0., 0.],
            "velocity_body": [vx, .009, .1], "angular": [0., 0., -.005],
            "goal_velocity": [0., 0., 0.]}}}

    monkeypatch.setattr(time, "monotonic", lambda: now)
    monkeypatch.setattr(time, "sleep", advance)
    monkeypatch.setattr(node, "_link_status", link_status)
    assert node._map_clear_stationary() is (expected and not drift and (basic == 1 or vx <= .02))


def test_teb_disconnected_goal_does_not_start_custom_tracking(tmp_path):
    node = prepared(tmp_path)
    node.external_source.ensure_connected = lambda: False
    assert node.set_goal(1.0, 0.0)[0] is False
    assert not node.nav.snapshot().active
    assert not node.external_source.goals


def test_teb_goal_forwarded_to_adapter(tmp_path):
    node = prepared(tmp_path)
    response = node.submit_task(goto())
    assert response["ok"]
    assert node.external_source.goals
    assert node.external_source.goals[0][0] == pytest.approx(1.0)
    assert str(response.get("message", "")).startswith("teb:")


def test_teb_suggestion_drives_safety_nav(tmp_path):
    node = prepared(tmp_path)
    assert node.submit_task(goto())["ok"]
    refresh(node)
    node.tick()
    decision = node.safety.last_decision
    assert decision.source == "nav"
    assert 0.0 < decision.linear_m_s <= 0.4 + 1e-6


def test_teb_stale_uses_teb_fault_code(tmp_path):
    node = prepared(tmp_path)
    assert node.submit_task(goto())["ok"]
    node.external_source.fresh = False
    refresh(node)
    node.tick()
    refresh(node)
    node.tick()
    task = node.ledger.task("task-teb")
    assert task["state"] == "paused"
    assert task["result"] == "teb_suggestion_stale"


def test_teb_goal_rejection_uses_teb_fault_code(tmp_path):
    node = prepared(tmp_path)
    assert node.submit_task(goto())["ok"]
    node.external_source.result = {"status": "goal_rejected",
                               "stamp_monotonic": time.monotonic()}
    refresh(node)
    node.tick()
    task = node.ledger.task("task-teb")
    assert task["state"] == "paused"
    assert task["result"] == "teb_goal_rejected"


def test_teb_goal_yaw_degrees_converted_to_radians(tmp_path):
    """任务层 yaw_deg 进入建议通道前必须转弧度（对抗审查 2026-11-25）。"""
    node = prepared(tmp_path)
    response = node.submit_task(dict(command="GOTO", task_id="task-yaw",
                                     command_id="cmd-yaw", x=1.0, y=0.0, yaw_deg=90.0))
    assert response["ok"]
    assert node.external_source.goals[0][2] == pytest.approx(math.pi / 2, abs=1e-6)


def test_teb_exploration_start_activates_suggestion_source(tmp_path):
    """START 探索也由 TEB 建议接管（此前只有 GOTO 激活，frontier 目标空转）。"""
    node = prepared(tmp_path)
    response = node.submit_task(dict(command="START", task_id="task-explore",
                                     command_id="cmd-explore"))
    assert response["ok"]
    assert node.ledger.task("task-explore")["state"] in ("accepted", "running")
    node.ledger.transition("task-explore", "running", "started")
    assert node._external_active() is True


def test_exploration_goal_forwarded_to_adapter(tmp_path):
    """frontier 目标走 nav.accept_goal，也必须补发给 TEB 建议通道。"""
    node = prepared(tmp_path)
    grid = node.map
    from host_ui.app.nav import PlanResult

    node._planned_path = (PlanResult(True, [(0., 0.), (1., .5)], "accepted"), grid)
    ok, message = node._submit_exploration_goal((1.0, 0.5), (0.0, 0.0, 0.0))
    assert ok, message
    assert node.external_source.goals
    assert node.external_source.goals[0][:2] == (pytest.approx(1.0), pytest.approx(0.5))


def test_shared_frontier_sends_observation_heading_on_selection_and_retry(tmp_path):
    node = prepared(tmp_path, exploration_controller="legacy")
    try:
        grid = node.map
        for y in range(grid.height):
            for x in range(47, grid.width):
                grid.set(x, y, -1)
        assert node.submit_task(dict(command="START", task_id="task-frontier",
                                     command_id="cmd-frontier"))["ok"]
        now = time.monotonic()
        pose = (0., 0., 15.)
        node._shared_frontier_tick(now, pose)
        node._pending_plan[0].result(timeout=15)
        node._shared_frontier_tick(now + .1, pose)
        sent = node.external_source.goals[-1]
        assert sent[:2] == pytest.approx(node._exploration_goal)
        assert sent[2] == pytest.approx(0.)
        assert node.nav.snapshot().goal[2] == pytest.approx(0.)

        node.nav.finish("blocked", "test obstacle")
        control = node._exploration_state_machine()
        status = node.transport.status()
        assert control.retry_blocked_frontier(now + 1., pose, status)
        node._pending_plan[0].result(timeout=15)
        assert control.retry_blocked_frontier(now + 1.1, pose, status)
        assert len(node.external_source.goals) == 2
        assert node.external_source.goals[-1] == pytest.approx(sent)
    finally:
        node.shutdown()


def test_setup_reads_teb_motion_block(tmp_path, monkeypatch):
    # Windows 解释器没有 socket.AF_UNIX；用 OSError 替代真实连接失败，
    # 保持生产代码不变（真实平台走 AF_UNIX）。
    from lite2_sim.onboard import planner_suggestion

    def no_unix(self, timeout):
        raise OSError("AF_UNIX unavailable on this test platform")

    monkeypatch.setattr(planner_suggestion.PlannerSuggestion, "_default_connect", no_unix)
    node = OnboardNode(config(), tmp_path / "tasks.json")
    node._setup_external_source()
    source = node.external_source
    assert source is not None
    assert source.socket_path == "/dev/shm/airace-teb.sock"
    assert getattr(node, "_motion_source_name", None) == "teb"
    codes = [event["code"] for event in node.events.recent(50)]
    assert "teb_motion_source" in codes


def test_only_teb_action_can_complete_live_goto(tmp_path):
    node = prepared(tmp_path, motion_source="custom", enabled=False)
    assert node.submit_task(goto())["ok"]

    def unexpected_update(*args, **kwargs):
        pytest.fail("live TEB navigation must not run the custom controller")

    node.nav.update = unexpected_update
    refresh(node)
    node.tick()
    assert node.ledger.task()["state"] == "running"
    node.external_source.result = {"status": "STATUS_SUCCEEDED",
                                   "stamp_monotonic": time.monotonic()}
    refresh(node)
    node.tick()
    assert node.ledger.task("task-teb")["state"] == "succeeded"


def test_teb_aborted_frontier_keeps_exploration_running(tmp_path):
    node = prepared(tmp_path)
    try:
        started = node.submit_task(dict(command="START", task_id="explore", command_id="start-explore"))
        assert started["ok"]
        source = node.external_source
        source.result = dict(status="STATUS_ABORTED", goal_id="frontier-a",
                             stamp_monotonic=time.monotonic())
        assert node._external_result_fault() == ""
        assert node.nav.state == "blocked"
        assert node.ledger.task()["state"] == "running"
        assert source.cancels == 1
    finally:
        node.shutdown()


def test_move_base_global_plan_failure_has_its_own_event(tmp_path):
    node = prepared(tmp_path)
    try:
        assert node.submit_task(goto())["ok"]
        node.external_source.result = dict(
            status="STATUS_ABORTED", goal_id=node._planner_goal_id,
            detail="Failed to find a valid plan. Even after executing recovery behaviors.",
            stamp_monotonic=time.monotonic(),
        )
        assert node._external_result_fault() == "teb_goal_rejected"
        assert any(e["code"] == "teb_global_plan_failed" for e in node.events.recent(20))
    finally:
        node.shutdown()


def test_late_result_from_old_goal_never_touches_new_goal(tmp_path):
    node = prepared(tmp_path)
    try:
        assert node.submit_task(goto())["ok"]
        active_goal = node._planner_goal_id
        assert active_goal
        node.external_source.result = dict(
            status="STATUS_ABORTED", goal_id="old-goal",
            stamp_monotonic=time.monotonic())
        assert node._external_result_fault() == ""
        assert node._planner_goal_id == active_goal
        assert node.ledger.task()["state"] == "running"
        assert node.nav.state == "following"
    finally:
        node.shutdown()


def test_probe_and_escape_do_not_override_teb_suggestion(tmp_path):
    node = prepared(tmp_path)
    try:
        assert node.submit_task(goto())["ok"]
        node.external_source.command = {"linear": 0.3, "angular": 0.2}
        node._exploration_probe = ("target", time.monotonic() + 10.0, None, -1, 0.0)
        assert node._apply_navigation_suggestion(None) == [0.3, 0.2]
        node._exploration_probe = None
        node._start_escape = {"target": (0.0, 0.0),
                              "started": time.monotonic(), "distance_m": 0.2}
        assert node._apply_navigation_suggestion(None) == [0.3, 0.2]
    finally:
        node.shutdown()


def test_stagnation_diagnostic_emits_chain_without_gating(tmp_path):
    node = prepared(tmp_path)
    try:
        assert node.submit_task(goto())["ok"]
        node.external_source.status_data = dict(
            linear_m_s=0.2, angular_rad_s=0.05, age_s=0.0,
            goal_id=node._planner_goal_id, last_seq=3, last_goal_age_s=0.0,
            last_status={"state": "ACTIVE", "cmd_frames": 4})
        base = time.monotonic()
        for offset in range(0, 7):
            node._tick_stagnation(base + offset)
        events = [event for event in node.events.recent(20)
                  if event["code"] == "teb_stagnation"]
        assert len(events) == 1
        chain = events[0]["detail"]["chain"]
        assert chain["goal_id"] == node._planner_goal_id
        assert chain["teb"]["linear_m_s"] == 0.2
        assert chain["bridge"]["last_sent"] is not None
        assert node.ledger.task()["state"] == "running"
        assert node.nav.state == "following"
        node.external_source.status_data.update(
            linear_m_s=0.0, angular_rad_s=0.0)
        node._tick_stagnation(base + 8)
        assert node._stagnation_since is None
    finally:
        node.shutdown()


def test_exploration_replans_when_active_teb_alternates_commands_and_zeros(tmp_path):
    node = prepared(tmp_path)
    try:
        assert node.submit_task(goto())["ok"]
        node.ledger.put_task("explore", "START", {}, "running")
        goal = node._planner_goal_id
        base = time.monotonic()
        node.external_source.status_data = dict(
            goal_id=goal, age_s=0., last_status={"state": "STATUS_ACTIVE", "goal_id": goal})
        for offset in range(16):
            node.external_source.status_data["linear_m_s"] = .03 if offset % 2 else 0.
            node._tick_stagnation(base + offset)
        assert node._planner_goal_id is None
        assert node.ledger.task()["state"] == "running"
        assert node.nav.state == "blocked"
        assert any(e["code"] == "teb_exploration_no_progress" for e in node.events.recent(20))
    finally:
        node.shutdown()


def test_goto_oscillation_stops_then_replans_only_once(tmp_path):
    node = prepared(tmp_path)
    try:
        assert node.submit_task(goto())["ok"]

        def abort():
            node.external_source.result = dict(status="STATUS_ABORTED",
                detail="Robot is oscillating. Even after executing recovery behaviors.",
                goal_id=node._planner_goal_id, stamp_monotonic=time.monotonic())
            return node._external_result_fault()

        first = node._planner_goal_id
        assert abort() == ""
        retry_at = node._pending_goto_replan["retry_at"]
        args = (node.ledger.task(), "", node._link_status())
        assert node._tick_goto_map_replan(retry_at - .1, *args)
        assert node._planner_goal_id is None
        assert node._tick_goto_map_replan(retry_at, *args)
        assert node._planner_goal_id and node._planner_goal_id != first
        assert abort() == "teb_goal_rejected"
        assert node._pending_goto_replan is None
    finally:
        node.shutdown()


@pytest.mark.parametrize("sent,age,replan", [(.01, 0., True), (.3, 0., True),
                                            (.5, 0., False), (.3, 1., False),
                                            (0., 0., False)])
def test_low_speed_retry_requires_confirmed_forward_output(tmp_path, sent, age, replan):
    node = prepared(tmp_path)
    try:
        assert node.submit_task(goto())["ok"]
        goal = node._planner_goal_id
        node.external_source.status_data = dict(
            goal_id=goal, age_s=0., linear_m_s=.3,
            last_status={"state": "STATUS_ACTIVE", "goal_id": goal})
        node.safety.last_decision.source = "nav"
        node.safety.last_decision.zero_reason = ""
        base = time.monotonic()
        for step in range(7):
            now = base + step
            node._tick_stagnation(now, {"execution": {
                "received_monotonic_s": now - age, "sent": [sent, 0.]}})
        assert (node._pending_goto_replan is not None) == replan
    finally:
        node.shutdown()


def test_execute_mode_never_runs_custom_tracking(tmp_path, monkeypatch):
    node = prepared(tmp_path)
    try:
        assert node._uses_external_navigation() is True

        def explode(*args, **kwargs):
            raise AssertionError("custom tracking must not run in execute mode")

        monkeypatch.setattr(node, "_update_navigation", explode)
        base = time.monotonic()
        now = base
        monkeypatch.setattr(time, "monotonic", lambda: now)
        assert node.submit_task(goto())["ok"]
        for offset in range(19):
            now = base + offset
            refresh(node, now)
            node.tick(now)
            assert node.ledger.task()["state"] == "running", node.ledger.task()
            assert node.nav.state == "following"
    finally:
        node.shutdown()


def test_stagnation_stop_requires_sustained_bridge_output(tmp_path, monkeypatch):
    node = prepared(tmp_path)
    try:
        node.config.update({"teb_motion": {"stagnation_stop_s": 3.0}})
        assert node.submit_task(goto())["ok"]
        node.external_source.status_data = dict(
            linear_m_s=0.2, angular_rad_s=0.0, age_s=0.0,
            goal_id=node._planner_goal_id, last_seq=1, last_goal_age_s=0.0)
        base = time.monotonic()
        for offset in range(0, 5):
            node._tick_stagnation(base + offset)
        assert node.ledger.task()["state"] == "running"
        monkeypatch.setattr(node, "_bridge_motion_confirmed", lambda now: True)
        for offset in range(5, 9):
            node._tick_stagnation(base + offset)
        assert node.ledger.task()["state"] == "paused"
        assert any(event["code"] == "teb_no_motion_stop"
                   for event in node.events.recent(20))
    finally:
        node.shutdown()


def test_snapshot_reports_teb_backend_and_frontier_selector(tmp_path):
    node = prepared(tmp_path)
    try:
        assert node.submit_task(dict(command="START", task_id="explore",
                                     command_id="start-explore"))["ok"]
        snap = node.snapshot()
        assert snap["motion_source"] == "teb"
        assert snap["navigation"]["backend"] == "teb"
        assert snap["navigation"]["goal_selector"] == "unified_frontier_v1"
        assert snap["planner_feedback"]["backend"] == "teb"
    finally:
        node.shutdown()


# ------------------------------------------------- 到点完成宽限（result grace）
def test_late_terminal_status_holds_zero_then_arrives(tmp_path):
    """终态 status 在到点后 0.5 s 才到：不暂停，随后 result 正常收口为 arrived。"""
    node = prepared(tmp_path)
    try:
        assert node.submit_task(goto())["ok"]
        goal = node._planner_goal_id
        source = node.external_source
        source.fresh = False
        source.status_data = dict(
            goal_id=goal, age_s=0.25, result_pending=False,
            result_grace_remaining_s=0.5,
            last_status=dict(state="STATUS_SUCCEEDED", cmd_frames=3,
                             cmd_vel_age_s=0.1, goal_id=goal, final=True))
        refresh(node)
        node.tick()
        assert node.ledger.task()["state"] == "running"
        assert node.safety.last_decision.linear_m_s == 0.0
        assert any(event["code"] == "teb_stop_settle"
                   for event in node.events.recent(20))
        source.result = dict(status="STATUS_SUCCEEDED", goal_id=goal,
                             stamp_monotonic=time.monotonic())
        refresh(node)
        node.tick()
        assert node.ledger.task("task-teb")["state"] == "succeeded"
    finally:
        node.shutdown()


def test_completion_status_without_frames_still_stale(tmp_path):
    """cmd_frames=0：不是到点正常停发，仍按 teb_suggestion_stale 停车。"""
    node = prepared(tmp_path)
    try:
        assert node.submit_task(goto())["ok"]
        source = node.external_source
        source.fresh = False
        source.status_data = dict(
            goal_id=node._planner_goal_id, age_s=0.2,
            last_status=dict(state="STATUS_SUCCEEDED", cmd_frames=0,
                             cmd_vel_age_s=0.05))
        refresh(node)
        node.tick()
        assert not any(event["code"] == "teb_stop_settle"
                       for event in node.events.recent(20))
        refresh(node)
        node.tick()
        task = node.ledger.task("task-teb")
        assert task["state"] == "paused"
        assert task["result"] == "teb_suggestion_stale"
    finally:
        node.shutdown()


def test_active_inside_completion_grace_holds_zero_without_stale(tmp_path):
    """适配器 ACTIVE、cmd_frames>0、source age 在宽限内：回零等待，不置 stale。"""
    node = prepared(tmp_path)
    try:
        assert node.submit_task(goto())["ok"]
        source = node.external_source
        source.fresh = False
        source.status_data = dict(
            goal_id=node._planner_goal_id, age_s=0.15,
            last_status=dict(state="ACTIVE", cmd_frames=2,
                             cmd_vel_age_s=0.15))
        refresh(node)
        node.tick()
        assert node.ledger.task()["state"] == "running"
        assert node.safety.last_decision.linear_m_s == 0.0
        assert node._external_stale is False
        assert any(event["code"] == "teb_stop_settle"
                   for event in node.events.recent(20))
    finally:
        node.shutdown()


def test_completion_grace_timeout_reports_event_then_pauses(tmp_path):
    """cmd_frames>0 但超过完成宽限仍无 result：记超时事件，再按 stale 停车。"""
    node = prepared(tmp_path)
    try:
        assert node.submit_task(goto())["ok"]
        goal = node._planner_goal_id
        source = node.external_source
        source.fresh = False
        source.status_data = dict(
            goal_id=goal, age_s=0.4,
            last_status=dict(state="STATUS_ACTIVE", cmd_frames=2,
                             cmd_vel_age_s=0.4))
        refresh(node)
        node.tick()  # 宽限内：回零等待
        assert node.ledger.task()["state"] == "running"
        assert node._teb_completing_goal_id == goal
        source.status_data.update(age_s=5.0, last_status=dict(
            state="STATUS_ACTIVE", cmd_frames=2, cmd_vel_age_s=5.0))
        refresh(node)
        node.tick()  # 宽限到期仍无 result
        assert any(event["code"] == "teb_completion_timeout"
                   for event in node.events.recent(20))
        assert node._teb_completing_goal_id is None
        refresh(node)
        node.tick()
        task = node.ledger.task("task-teb")
        assert task["state"] == "paused"
        assert task["result"] == "teb_suggestion_stale"
    finally:
        node.shutdown()


def test_backend_settle_reads_status_without_consuming_result(tmp_path):
    """settle 判定只读 status()；破坏性 take 只能发生在主 tick 路径。"""
    from lite2_sim.onboard.teb_backend import TebSuggestionBackend, result_grace_s

    node = prepared(tmp_path)
    try:
        assert node.submit_task(goto())["ok"]
        source = node.external_source
        source.fresh = False
        source.result = dict(status="STATUS_SUCCEEDED",
                             stamp_monotonic=time.monotonic())
        source.status_data = dict(
            result_pending=True, goal_id=node._planner_goal_id,
            last_status=dict(state="STATUS_SUCCEEDED", cmd_frames=3,
                             cmd_vel_age_s=0.2))
        assert result_grace_s(source) == pytest.approx(1.0)  # 3×0.3 钳到下限
        backend = TebSuggestionBackend()
        settle = backend._stop_settle(node)
        assert settle is not None
        assert settle["state"] == "STATUS_SUCCEEDED"
        assert source.result is not None  # 未被消费
        assert node.ledger.task()["state"] == "running"
    finally:
        node.shutdown()


def test_stale_detail_includes_cmd_vel_age_and_result_grace(tmp_path):
    node = prepared(tmp_path)
    try:
        assert node.submit_task(goto())["ok"]
        goal = node._planner_goal_id
        source = node.external_source
        source.fresh = False
        source.status_data = dict(
            goal_id=goal, age_s=2.0, result_grace_remaining_s=0.0,
            last_status=dict(state="STATUS_ACTIVE", cmd_frames=3,
                             cmd_vel_age_s=2.0))
        refresh(node)
        node.tick()
        refresh(node)
        node.tick()
        assert node.ledger.task("task-teb")["result"] == "teb_suggestion_stale"
        detail = node._fault_detail("teb_suggestion_stale") or ""
        assert "cmd_vel_age_s=2.0" in detail
        assert "result_grace_remaining_s=0.0" in detail
    finally:
        node.shutdown()
