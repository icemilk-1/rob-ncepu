"""Targeted onboard migration tests without ROS, SDK sockets or simulator scenes."""
from concurrent.futures import Future
import json
import math
from pathlib import Path
import threading
import time

import pytest

from host_ui.app.config import Config
from host_ui.app.node import HostNode
from host_ui.app.nav import PointNavigator
from host_ui.app.types import Frame, GridMap
from lite2_sim.onboard.missions import MissionLedger
from test_teb_motion_source import FakeSource

from lite2_sim.onboard.runtime import (DIAGNOSTIC_BUDGET_BYTES, OnboardNode, PATH_PREVIEW_MAX_POINTS,
                                       bounded_diagnostic, bounded_path_points, diagnostic_size)
from lite2_sim.onboard.transport import OnboardExecutionTransport, ShadowRosTransport, sample_age


@pytest.fixture(autouse=True)
def deterministic_exploration_jobs(monkeypatch, request):
    """Run state-machine tests without depending on child startup timing."""
    if request.node.name.startswith("test_spawned_planner"):
        return

    class ImmediateExecutor:
        def __init__(self, **kwargs):
            pass

        def submit(self, work, *args):
            future = Future()
            future.set_result(work(*args))
            return future

        def shutdown(self, **kwargs):
            pass

    monkeypatch.setattr("lite2_sim.onboard.runtime.ProcessPoolExecutor", ImmediateExecutor)


@pytest.mark.parametrize(("unknown_x", "expected_speed"), [(.4, .25), (.1, 0.)])
def test_shared_collision_preview_slows_or_stops_before_unknown(unknown_x, expected_speed):
    grid = GridMap(30, 20, .1, (-1., -1., 0.), data=bytes(600), name="map")
    grid.set(*grid.world_to_index(unknown_x + .01, .05), 255)
    navigator = PointNavigator({"shared_exploration_core_enabled": True,
                                "inflate_m": 0., "collision_horizon_s": 1.}, {})
    blocked = navigator._blocked_for(grid)
    pose = (.05, .05, 0.)
    assert not navigator._preview_clear(grid, blocked, pose, .5, 0., 1.)
    linear, angular = navigator._safe_command(grid, blocked, pose, .5, 0.)
    assert linear == pytest.approx(expected_speed)
    assert angular == 0.
    if linear:
        assert navigator._preview_clear(grid, blocked, pose, linear, angular, 1.)


def config():
    return Config({"map": {"demo": False}, "explore": {"exploration_controller": "sim_ported"}})


def prepared_node(tmp_path, settings=None):
    node = OnboardNode(settings if settings is not None else config(), tmp_path / "tasks.json")
    transport = ShadowRosTransport({"limits": node.config.get("limits")}, node._callbacks)
    node.transport = transport
    node.load_map(GridMap(60, 40, .1, (-3., -2., 0.), data=bytes(2400), name="map"))
    refresh(node)
    return node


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
            state=dict(received=now, command_received=now, basic=6, rpy_deg=[0., 0., 0.], joystick=[0., 0., 0.])))
    node._on_frame(Frame("onboard_ros", now, (0., 0., 0.), (0., 0., 0.), basic=6))
    node.last_operator_activity = now


def command(kind="GOTO", task_id="task-one", command_id="command-one", **kwargs):
    result = dict(command=kind, task_id=task_id, command_id=command_id)
    if kind == "GOTO":
        result.update(x=1., y=0.)
    result.update(kwargs)
    return result


def test_ledger_repeated_command_runs_once_and_rejects_conflict(tmp_path):
    ledger = MissionLedger(tmp_path / "ledger.json")
    calls = []
    payload = command()
    def action(request):
        calls.append(request)
        return {"ok": True}
    assert ledger.execute(payload, action)["ok"]
    assert ledger.execute(payload, action)["duplicate"]
    assert ledger.execute(dict(payload, x=2.), action)["conflict"]
    assert len(calls) == 1


def test_restart_interrupts_task_and_never_replays_reserved_command(tmp_path):
    path = tmp_path / "tasks.json"
    ledger = MissionLedger(path)
    ledger.put_task("t", "START", {}, "running")
    ledger.data["commands"]["old"] = dict(digest="d", pending=True, task_id="t")
    ledger._save()
    loaded = MissionLedger(path)
    assert loaded.task("t")["state"] == "interrupted"
    assert loaded.task() is None
    assert loaded.data["commands"]["old"]["response"]["state"] == "interrupted"


def test_sample_age_preserves_source_age_and_rejects_clock_mismatch():
    sample = dict(age_s=.11, received_monotonic_s=10.)
    assert sample_age(sample, 10.2) == pytest.approx(.31)
    assert sample_age(sample, 9.) == float("inf")


def test_diagnostics_stay_bounded_and_flag_omissions():
    """A long mission must never push one status frame past the IPC caps again."""
    status = dict(task_count=400, active_task_id="7",
                  tasks=[dict(task_id="7", request=dict(x=1.))],
                  victim_tracks=[dict(target_id=str(i), note="y" * 120) for i in range(800)],
                  rescue_target_records=[dict(target_id=str(i), note="z" * 120) for i in range(800)],
                  candidate=dict(linear_m_s=0.), motion_output_enabled=True,
                  map=dict(width=60, height=40))
    assert diagnostic_size(status) > DIAGNOSTIC_BUDGET_BYTES
    slim = bounded_diagnostic(status)
    assert diagnostic_size(slim) <= DIAGNOSTIC_BUDGET_BYTES
    assert slim["task_count"] == 400 and slim["active_task_id"] == "7"
    assert slim["tasks"] == status["tasks"]
    assert slim["candidate"] == dict(linear_m_s=0.)
    assert "victim_tracks" in slim["diagnostic_truncated"]
    assert "rescue_target_records" in slim["diagnostic_truncated"]
    small = dict(task_count=0, tasks=[], candidate={})
    assert bounded_diagnostic(small) is small


def test_path_preview_decimation_keeps_endpoints():
    points = [[float(i), 0.] for i in range(PATH_PREVIEW_MAX_POINTS * 7)]
    kept = bounded_path_points(points)
    assert kept[0] == points[0] and kept[-1] == points[-1]
    assert len(kept) <= PATH_PREVIEW_MAX_POINTS + 1
    short = [[0., 0.]]
    assert bounded_path_points(short) is short


def test_same_input_reuses_original_plan_and_pure_pursuit(tmp_path):
    node = prepared_node(tmp_path)
    host = HostNode(config())
    assert node.config.get("nav") == host.config.get("nav")
    assert node.config.get("explore") == host.config.get("explore")
    grid, pose, now = node.map, (0., 0., 0.), time.monotonic()
    assert node.nav.set_goal(1., 0., None, grid, pose, now) == host.nav.set_goal(1., 0., None, grid, pose, now)
    assert node.nav.snapshot().path == host.nav.snapshot().path
    assert node.nav.update(now + .04, pose, grid) == host.nav.update(now + .04, pose, grid)
    assert node.navigation_source_identity == host.navigation_source_identity
    host.shutdown()


def test_offline_closed_loop_map_pose_to_shadow_velocity_candidate(tmp_path):
    node = prepared_node(tmp_path)
    now = time.monotonic()
    assert node.submit_task(command())["ok"]
    node.tick(now + .04)
    candidate = node.transport.candidate
    assert candidate["linear_m_s"] > 0.
    assert candidate["shadow"] is True
    assert candidate["motion_output_enabled"] is False
    assert node.nav.snapshot().path


@pytest.mark.parametrize("failure", ["cancel", "operator", "stale_localization", "bridge_failure"])
def test_live_goto_only_sends_with_lease_and_keeps_it_until_disarm(tmp_path, monkeypatch, failure):
    now = 100.0
    monkeypatch.setattr(time, "monotonic", lambda: now)
    node = OnboardNode(config(), tmp_path / "online-tasks.json", control_socket="/fake/control.sock")
    node.external_source = FakeSource()
    transport = OnboardExecutionTransport({"limits": node.config.get("limits")},
        node._callbacks, node.control_socket)
    node.transport = transport
    transport.authorization = node._can_execute_navigation
    calls = []
    diagnostics = {}

    def bridge_request(action, **kwargs):
        calls.append((action, kwargs))
        if action == "acquire":
            return {"ok": True, "token": "a" * 48}
        if action == "velocity" and kwargs["linear_m_s"] > 0 and failure == "bridge_failure":
            raise OSError("bridge disconnected")
        return {"ok": True}

    monkeypatch.setattr(transport, "_request", bridge_request)
    monkeypatch.setattr(transport, "publish_diagnostic", diagnostics.__setitem__)
    node.load_map(GridMap(60, 40, .1, (-3., -2., 0.), data=bytes(2400), name="map"))
    refresh(node)
    transport._data["execution"]["command_source"] = "onboard_local"
    assert not node.arm()[0]
    node.set_operator(1)
    assert node.arm()[0]
    # A long task history previously overflowed the ROS ingress frame limit.
    task_snapshot = node.task_snapshot
    history = [{"task_id": str(i), "detail": "x" * 450} for i in range(334)]
    monkeypatch.setattr(node, "task_snapshot", lambda: dict(
        task_snapshot(), active_task_id="7", tasks=history))
    node.tick()
    assert calls[-1][0] == "velocity" and calls[-1][1]["linear_m_s"] == 0
    assert diagnostics["navigation_status"]["motion_output_enabled"] is True
    assert diagnostics["navigation_status"]["candidate"]["motion_output_enabled"] is False
    assert diagnostics["navigation_status"]["task_count"] == len(history)
    assert diagnostics["navigation_status"]["tasks"] == [history[7]]
    assert node.submit_task(command())["ok"]
    now += 0.04
    node.tick()
    assert any(action == "velocity" and 0 < data["linear_m_s"] <= 0.12 + 1e-6
                   for action, data in calls)
    if failure == "cancel":
        assert node.submit_task(command("CANCEL", command_id="cancel"))["ok"]
    elif failure == "operator":
        node.release_operator(1)
    elif failure == "stale_localization":
        transport._data["localization"]["valid"] = False
        now += 0.04
        node.tick()
        assert node.ledger.task("task-one")["state"] == "running"
        assert calls[-1][1]["linear_m_s"] == calls[-1][1]["angular_rad_s"] == 0.
        now += 1.01
        refresh(node)
        transport._data["execution"]["command_source"] = "onboard_local"
        transport._data["localization"]["valid"] = False
        node.tick()
    else:
        now += 0.04
        node.tick()
    assert node.ledger.task("task-one")["state"] != "running"
    assert not node.last_stop["sdk_stop_confirmed"]
    if failure == "bridge_failure":
        assert not transport.owns_control()
        assert calls[-1][0] == "stop"
    else:
        # Sticky arming: task stops and sensor faults keep the bridge lease.
        # Only an explicit disarm releases it.
        assert transport.owns_control()
        assert node.last_stop["acknowledgement_scope"] == "local_bridge_lease_kept"
        assert node.disarm()[0]
        assert calls[-1][0] == "stop"
        assert not transport.owns_control()
    node.shutdown()


def live_node(tmp_path, monkeypatch, settings=None, options=None):
    """Build an execute-mode node whose bridge requests are captured, not sent."""
    clock = {"now": 100.0}
    monkeypatch.setattr(time, "monotonic", lambda: clock["now"])
    node = OnboardNode(settings if settings is not None else config(),
                       tmp_path / "live-tasks.json", control_socket="/fake/control.sock")
    node.external_source = FakeSource()
    transport = OnboardExecutionTransport(
        dict({"limits": node.config.get("limits")}, **(options or {})),
        node._callbacks, node.control_socket)
    node.transport = transport
    transport.authorization = node._can_execute_navigation
    calls = []

    def bridge_request(action, **kwargs):
        calls.append((action, kwargs))
        if action == "acquire":
            return {"ok": True, "token": "a" * 48}
        return {"ok": True}

    monkeypatch.setattr(transport, "_request", bridge_request)
    monkeypatch.setattr(transport, "publish_diagnostic", lambda *args: None)
    node.load_map(GridMap(60, 40, .1, (-3., -2., 0.), data=bytes(2400), name="map"))
    for y in range(node.map.height):
        for x in range(48, node.map.width):
            node.map.set(x, y, 255)
    refresh(node, clock["now"])
    transport._data["execution"]["command_source"] = "onboard_local"
    node.set_operator(1)
    assert node.arm()[0]
    return node, transport, calls, clock


def test_live_start_exploration_uses_shared_navigation_and_execution_path(tmp_path, monkeypatch):
    node, transport, calls, clock = live_node(tmp_path, monkeypatch)
    try:
        response = node.submit_task(command("START", task_id="explore", command_id="start"))
        assert response["ok"] is True, response
        assert response["state"] == "running"
        assert response["message"] != "实机执行入口当前仅支持点目标 GOTO"
        assert node.ledger.task("explore")["kind"] == "START"
        assert node.ledger.task("explore")["state"] == "running"
        assert node.exploration_state["state"] == "active"
        assert node._can_execute_navigation() is True
        clock["now"] += .04
        node.tick(clock["now"])
        assert node.nav.state in ("following", "aligning")
        assert any(action == "velocity" and 0 < data["linear_m_s"] <= 0.12 + 1e-6
                   for action, data in calls), calls
        assert transport.owns_control()
    finally:
        node.shutdown()


@pytest.mark.parametrize("kind", ["START", "GOTO"])
def test_live_motion_task_kinds_are_authorized(tmp_path, monkeypatch, kind):
    node, _, _, _ = live_node(tmp_path, monkeypatch)
    task_id = "task-" + kind.lower()
    try:
        response = node.submit_task(command(kind, task_id=task_id,
                                            command_id="start-" + kind.lower()))
        assert response["ok"] is True, response
        assert node.ledger.task(task_id)["state"] == "running"
        assert node._can_execute_navigation() is True
    finally:
        node.shutdown()


def test_only_running_motion_tasks_authorize_the_bridge(tmp_path, monkeypatch):
    node, transport, _, _ = live_node(tmp_path, monkeypatch)
    try:
        assert node._can_execute_navigation() is False
        assert node.submit_task(command("START", task_id="start", command_id="c-start"))["ok"]
        assert node._can_execute_navigation() is True
        assert node.submit_task(command("PAUSE", task_id="start",
                                        command_id="c-pause"))["state"] == "paused"
        assert node._can_execute_navigation() is False
        # Sticky arming: pausing keeps the bridge lease, so RESUME needs no re-arm.
        assert transport.owns_control()
        assert node.submit_task(command("RESUME", task_id="start",
                                        command_id="c-resume"))["state"] == "running"
        assert node._can_execute_navigation() is True
        assert node.submit_task(command("CANCEL", task_id="start",
                                        command_id="c-cancel"))["state"] == "cancelled"
        assert node._can_execute_navigation() is False
        for kind in ("PAUSE", "RESUME", "CANCEL", "RETURN", "ABORT", "UNKNOWN"):
            node.ledger.put_task("fake-" + kind, kind, {}, "running")
            assert node._can_execute_navigation() is False
    finally:
        node.shutdown()


@pytest.mark.parametrize(("fault", "damage", "expected"), [
    ("stale_lidar",
     lambda transport: transport._data["sensors"]["lidar"].update(age_s=10.),
     "stale_lidar"),
    ("stale_depth",
     lambda transport: transport._data["sensors"]["depth"].update(age_s=10.),
     "stale_depth"),
    ("estop", lambda transport: None, "estop"),
    ("operator_link_timeout", lambda transport: None, "operator_link_timeout"),
])
def test_live_start_is_rejected_by_safety_preflight(tmp_path, monkeypatch, fault, damage,
                                                    expected):
    node, transport, calls, clock = live_node(tmp_path, monkeypatch)
    try:
        damage(transport)
        if fault == "estop":
            node.safety.engage_estop("test")
        elif fault == "operator_link_timeout":
            node.last_operator_activity = clock["now"] - 10.
        task_id = "rejected-" + fault
        response = node.submit_task(command("START", task_id=task_id,
                                            command_id="start-" + fault))
        assert response["ok"] is False
        assert response["state"] == "rejected"
        assert response["message"] == expected
        assert node.ledger.task(task_id)["state"] == "rejected"
        assert node.exploration_state["state"] == "idle"
        assert node.ledger.snapshot()["active_task_id"] is None
        assert not any(action == "velocity" and data.get("linear_m_s")
                       for action, data in calls)
    finally:
        node.shutdown()


def test_live_start_rejection_keeps_code_and_adds_lease_detail(tmp_path, monkeypatch):
    """原因码保持契约不变，detail 给出可读的租约年龄与阈值。"""
    node, transport, calls, clock = live_node(tmp_path, monkeypatch)
    try:
        node.last_operator_activity = clock["now"] - 10.
        response = node.submit_task(command("START", task_id="detail-reject",
                                            command_id="start-detail"))
        assert response["ok"] is False
        assert response["message"] == "operator_link_timeout"
        assert response["state"] == "rejected"
        assert "已 10.0 s 未收到控制台心跳" in response["detail"]
        assert "2.5" in response["detail"]
        assert node.ledger.task("detail-reject")["state"] == "rejected"
        assert not any(action == "velocity" and data.get("linear_m_s")
                       for action, data in calls)
    finally:
        node.shutdown()


def test_lease_keepalive_holds_control_through_slow_ticks(monkeypatch):
    """A slow planner tick refreshes ownership with zero instead of old motion."""
    clock = {"now": 100.0}
    monkeypatch.setattr(time, "monotonic", lambda: clock["now"])
    transport = OnboardExecutionTransport({"limits": {}}, lambda *args, **kwargs: None,
                                           "/fake/control.sock")
    transport._keepalive_stop.set()      # drive the keepalive deterministically
    calls = []

    def bridge_request(action, **kwargs):
        calls.append((action, dict(kwargs)))
        if action == "acquire":
            return {"ok": True, "token": "a" * 48}
        return {"ok": True}

    monkeypatch.setattr(transport, "_request", bridge_request)
    assert transport.arm()[0]
    assert transport.owns_control()
    clock["now"] += 0.05
    count = len(calls)
    transport._keepalive_once()
    assert len(calls) == count                     # fresh command: nothing to do
    clock["now"] += 0.60                           # one exploration planning tick
    transport._keepalive_once()
    action, payload = calls[-1]
    assert action == "velocity"
    assert payload["linear_m_s"] == 0.
    assert payload["angular_rad_s"] == 0.
    assert transport.owns_control()                # lease survived the stall
    clock["now"] += 3.0                            # control loop presumed dead
    count = len(calls)
    transport._keepalive_once()
    assert len(calls) == count                     # keepalive must not mask a hang
    transport.revoke()
    assert not transport.owns_control()
    clock["now"] += 1.0
    count = len(calls)
    transport._keepalive_once()
    assert len(calls) == count                     # released: no keepalive traffic


@pytest.mark.parametrize("failure", [TimeoutError("timed out"), ValueError("stale_local_command")])
def test_transient_velocity_failure_retries_with_fresh_zero(tmp_path, monkeypatch, failure):
    node, transport, calls, clock = live_node(tmp_path, monkeypatch)
    request = transport._request
    motion_sequences = []

    def fail_once(action, **kwargs):
        if action == "velocity" and kwargs["linear_m_s"] > 0:
            motion_sequences.append(kwargs["sequence"])
            clock["now"] += .04
            raise failure
        return request(action, **kwargs)

    monkeypatch.setattr(transport, "_request", fail_once)
    try:
        transport._send_control_velocity(.05, .01, clock["now"])
        assert len(motion_sequences) == 1
        assert calls[-1][0] == "velocity"
        zero = calls[-1][1]
        assert (zero["linear_m_s"], zero["angular_rad_s"]) == (0., 0.)
        assert zero["created_monotonic_s"] == clock["now"]
        assert zero["sequence"] > motion_sequences[0]
        assert transport.owns_control()
    finally:
        node.shutdown()


def test_software_fault_keeps_lease_but_disarm_releases(tmp_path, monkeypatch):
    """Only a human disarm/e-stop drops the bridge lease; faults keep it armed."""
    node, transport, calls, clock = live_node(tmp_path, monkeypatch)
    try:
        assert node.submit_task(command("START"))["ok"]
        assert transport.owns_control()
        node._halt("stale_lidar", "paused")
        assert transport.owns_control()
        assert node.last_stop["acknowledgement_scope"] == "local_bridge_lease_kept"
        # A recoverable fault arms the automatic continue, a human disarm
        # cancels it (manual action always wins over automatic continuation).
        assert node._auto_resume is not None
        assert node.disarm()[0]
        assert node._auto_resume is None
        assert not transport.owns_control()
    finally:
        node.shutdown()


@pytest.mark.parametrize("local_token_retained", [False, True])
def test_lease_loss_auto_rearms_and_auto_resumes(tmp_path, monkeypatch,
                                                 local_token_retained):
    node, transport, calls, clock = live_node(tmp_path, monkeypatch)
    try:
        assert node.submit_task(command("START"))["ok"]
        base = sum(action == "prepare" for action, _ in calls)
        if not local_token_retained:
            transport._token = None
        transport._data["execution"]["control"].update(armed=False, mode_confirmed=False)
        node.tick(clock["now"])
        assert node.ledger.task()["state"] == "paused"
        assert node.last_stop["reason"] == "execution_control_lost"
        assert not transport.owns_control()
        clock["now"] += 12.
        refresh(node)
        transport._data["execution"]["command_source"] = "onboard_local"
        deadline = time.time() + 2.0
        while not transport.owns_control() and time.time() < deadline:
            node.tick(clock["now"])
            time.sleep(.02)
        # Unintended loss is re-armed automatically; the paused mission then
        # continues by itself once the preflight passes. Only an explicit
        # operator pause/cancel, a terminal result or an e-stop ends it.
        assert transport.owns_control()
        assert sum(action == "prepare" for action, _ in calls) == base + 1
        clock["now"] += 3.
        refresh(node, clock["now"])
        transport._data["execution"]["command_source"] = "onboard_local"
        node.tick(clock["now"])
        assert node.ledger.task()["state"] == "running"
        assert any(event["code"] == "task_auto_resumed"
                   for event in node.events.recent(50))
    finally:
        node.shutdown()


def test_operator_heartbeat_loss_pauses_goto_then_auto_resumes(tmp_path, monkeypatch):
    """Console heartbeat gap pauses motion but keeps the mission; recovery continues it."""
    node, transport, calls, clock = live_node(tmp_path, monkeypatch)
    try:
        response = node.submit_task(command("GOTO", task_id="goto-lease",
                                            command_id="goto-lease"))
        assert response["ok"] is True, response
        clock["now"] += .04
        node.tick(clock["now"])
        node.last_operator_activity = clock["now"] - 10.
        clock["now"] += .04
        node.tick(clock["now"])
        assert node.ledger.task("goto-lease")["state"] == "paused"
        assert node.last_stop["reason"] == "operator_link_timeout"
        assert node.transport.candidate["linear_m_s"] == 0.
        assert node._auto_resume is not None
        # A stale lease must never move the robot, even past the retry delay.
        clock["now"] += 3.
        node.tick(clock["now"])
        assert node.ledger.task("goto-lease")["state"] == "paused"
        assert node.transport.candidate["linear_m_s"] == 0.
        assert node.transport.candidate["angular_rad_s"] == 0.
        # Heartbeat returns: the same mission continues without a manual RESUME.
        clock["now"] += 1.
        refresh(node, clock["now"])
        transport._data["execution"]["command_source"] = "onboard_local"
        node.note_operator_activity()
        node.tick(clock["now"])
        assert node.ledger.task("goto-lease")["state"] == "running"
        assert node.nav.state in ("following", "aligning")
        assert any(event["code"] == "task_auto_resumed"
                   for event in node.events.recent(80))
    finally:
        node.shutdown()


def test_operator_release_keeps_exploration_and_auto_resumes_on_reclaim(tmp_path,
                                                                        monkeypatch):
    """A dropped console page pauses exploration; reclaiming control continues it."""
    node, transport, calls, clock = live_node(tmp_path, monkeypatch)
    try:
        assert node.submit_task(command("START", task_id="explore",
                                        command_id="start-explore"))["ok"]
        clock["now"] += .04
        node.tick(clock["now"])
        assert node.exploration_state["state"] == "active"
        # Lease/server cleanup path when the operator's client goes away: the
        # HTTP layer releases the lease and then calls stop_all for every
        # disconnect, without any operator intent.
        node.release_operator(1)
        node.stop_all("客户端断开，零速")
        assert node.ledger.task("explore")["state"] == "paused"
        assert node.exploration_state["state"] == "paused"
        assert not any(event["code"] == "exploration_cancel"
                       for event in node.events.recent(40))
        clock["now"] += 3.
        node.tick(clock["now"])
        assert node.ledger.task("explore")["state"] == "paused"
        assert node.transport.candidate["linear_m_s"] == 0.
        # The page reconnects and claims the lease again.
        clock["now"] += 3.
        refresh(node, clock["now"])
        transport._data["execution"]["command_source"] = "onboard_local"
        node.set_operator(1)
        node.tick(clock["now"])
        assert node.ledger.task("explore")["state"] == "running"
        assert node.exploration_state["state"] == "active"
        # The rescue/target lifecycle must resume with the exploration task,
        # exactly like a manual RESUME does.
        assert node.rescue_mission.state != "paused"
        assert any(event["code"] == "task_auto_resumed"
                   for event in node.events.recent(80))
    finally:
        node.shutdown()


def test_manual_teleop_wins_over_pending_auto_resume(tmp_path, monkeypatch):
    """Operator takeover during a fault pause must cancel the auto-continue."""
    node, transport, calls, clock = live_node(tmp_path, monkeypatch)
    try:
        assert node.submit_task(command("GOTO", task_id="goto-teleop",
                                        command_id="goto-teleop"))["ok"]
        clock["now"] += .04
        node.tick(clock["now"])
        transport._data["sensors"]["depth"].update(valid=False, age_s=10.)
        clock["now"] += .04
        node.tick(clock["now"])
        assert node.ledger.task("goto-teleop")["state"] == "paused"
        assert node._auto_resume is not None
        # Sensor recovers, but the operator is manually driving: no auto resume.
        clock["now"] += 3.
        refresh(node, clock["now"])
        transport._data["execution"]["command_source"] = "onboard_local"
        node.note_operator_activity()
        node.safety.set_teleop(.2, .0, True)
        node.tick(clock["now"])
        assert node.ledger.task("goto-teleop")["state"] == "paused"
        assert node._auto_resume is None
        assert not any(event["code"] == "task_auto_resumed"
                       for event in node.events.recent(80))
    finally:
        node.shutdown()


def test_auto_resume_gives_up_after_bounded_start_failures(tmp_path, monkeypatch):
    from lite2_sim.onboard.runtime import AUTO_RESUME_MAX_ATTEMPTS

    node, transport, calls, clock = live_node(tmp_path, monkeypatch)
    try:
        assert node.submit_task(command("GOTO", task_id="goto-retry",
                                        command_id="goto-retry"))["ok"]
        clock["now"] += .04
        node.tick(clock["now"])
        node._halt("stale_depth", "paused")
        assert node._auto_resume is not None
        # The planner adapter is gone: every resume attempt fails fast. After
        # the bounded attempts the runtime asks the operator instead of looping.
        node.external_source = None
        node._auto_resume["attempts"] = AUTO_RESUME_MAX_ATTEMPTS - 1
        node._auto_resume["retry_at"] = clock["now"]
        clock["now"] += .04
        node.tick(clock["now"])
        assert node.ledger.task("goto-retry")["state"] == "paused"
        assert node._auto_resume is None
        assert any(event["code"] == "task_auto_resume_failed"
                   for event in node.events.recent(80))
    finally:
        node.shutdown()


def test_stale_depth_pauses_goto_then_auto_resumes_when_fresh(tmp_path, monkeypatch):
    node, transport, calls, clock = live_node(tmp_path, monkeypatch)
    try:
        assert node.submit_task(command("GOTO", task_id="goto-depth",
                                        command_id="goto-depth"))["ok"]
        clock["now"] += .04
        node.tick(clock["now"])
        transport._data["sensors"]["depth"].update(valid=False, age_s=10.)
        clock["now"] += .04
        node.tick(clock["now"])
        assert node.ledger.task("goto-depth")["state"] == "paused"
        assert node.last_stop["reason"] == "stale_depth"
        assert node.transport.candidate["linear_m_s"] == 0.
        assert node._auto_resume is not None
        clock["now"] += 3.
        refresh(node, clock["now"])
        transport._data["execution"]["command_source"] = "onboard_local"
        node.tick(clock["now"])
        assert node.ledger.task("goto-depth")["state"] == "running"
        assert any(event["code"] == "task_auto_resumed"
                   for event in node.events.recent(80))
    finally:
        node.shutdown()


def test_manual_pause_is_never_auto_resumed(tmp_path, monkeypatch):
    node, transport, calls, clock = live_node(tmp_path, monkeypatch)
    try:
        assert node.submit_task(command("START", task_id="explore",
                                        command_id="start-explore"))["ok"]
        clock["now"] += .04
        node.tick(clock["now"])
        paused = node.submit_task(command("PAUSE", task_id="explore",
                                          command_id="pause-explore"))
        assert paused["state"] == "paused"
        assert node._auto_resume is None
        for _ in range(3):
            clock["now"] += 3.
            refresh(node, clock["now"])
            transport._data["execution"]["command_source"] = "onboard_local"
            node.tick(clock["now"])
        assert node.ledger.task("explore")["state"] == "paused"
        assert not any(event["code"] == "task_auto_resumed"
                       for event in node.events.recent(60))
    finally:
        node.shutdown()


def test_manual_stop_reason_is_not_auto_resumed(tmp_path, monkeypatch):
    node, transport, calls, clock = live_node(tmp_path, monkeypatch)
    try:
        assert node.submit_task(command("GOTO", task_id="goto-stop",
                                        command_id="goto-stop"))["ok"]
        clock["now"] += .04
        node.tick(clock["now"])
        node.stop_all("操作者立即停车")
        assert node.ledger.task("goto-stop")["state"] == "paused"
        assert node._auto_resume is None
        for _ in range(3):
            clock["now"] += 3.
            refresh(node, clock["now"])
            transport._data["execution"]["command_source"] = "onboard_local"
            node.tick(clock["now"])
        assert node.ledger.task("goto-stop")["state"] == "paused"
        assert not any(event["code"] == "task_auto_resumed"
                       for event in node.events.recent(60))
    finally:
        node.shutdown()


def test_only_recoverable_faults_are_auto_resumed():
    for reason in ("stale_depth", "stale_lidar", "stale_state", "map_invalid",
                   "localization_invalid", "operator_link_timeout",
                   "execution_control_lost", "teb_suggestion_stale"):
        assert OnboardNode._auto_resume_eligible(reason), reason
    # Human actions and terminal planning outcomes must stay manual. A TEB goal
    # rejection repeats deterministically, so retrying it would loop forever.
    for reason in ("estop", "task_paused", "task_cancelled", "planning_rejected",
                   "controller_exception", "teb_no_motion", "teb_goal_rejected",
                   "操作者立即停车", "趴下前自动解除使能"):
        assert not OnboardNode._auto_resume_eligible(reason), reason


def test_cancel_after_fault_pause_clears_auto_resume(tmp_path, monkeypatch):
    node, transport, calls, clock = live_node(tmp_path, monkeypatch)
    try:
        assert node.submit_task(command("GOTO", task_id="goto-cancel",
                                        command_id="goto-cancel"))["ok"]
        clock["now"] += .04
        node.tick(clock["now"])
        transport._data["sensors"]["depth"].update(valid=False, age_s=10.)
        clock["now"] += .04
        node.tick(clock["now"])
        assert node._auto_resume is not None
        cancelled = node.submit_task(command("CANCEL", task_id="goto-cancel",
                                             command_id="cancel-goto"))
        assert cancelled["state"] == "cancelled"
        assert node._auto_resume is None
        clock["now"] += 3.
        refresh(node, clock["now"])
        transport._data["execution"]["command_source"] = "onboard_local"
        node.tick(clock["now"])
        assert node.ledger.task("goto-cancel")["state"] == "cancelled"
        assert node.ledger.task() is None
        assert not any(event["code"] == "task_auto_resumed"
                       for event in node.events.recent(60))
    finally:
        node.shutdown()


def test_goto_survives_heartbeat_and_sensor_faults_until_arrival(tmp_path, monkeypatch):
    """Field log replay: two transient faults must not end the mission.

    The reported incident was GOTO -> console heartbeat timeout -> reconnect ->
    stale_depth; the robot stopped and required a manual restart. Only reaching
    the destination may complete the task.
    """
    node, transport, calls, clock = live_node(tmp_path, monkeypatch)
    try:
        assert node.submit_task(command("GOTO", task_id="goto-chain",
                                        command_id="goto-chain"))["ok"]
        clock["now"] += .04
        node.tick(clock["now"])

        def recover():
            refresh(node, clock["now"])
            transport._data["execution"]["command_source"] = "onboard_local"
            node.note_operator_activity()
            node.tick(clock["now"])

        # 1) console heartbeat loss: zero velocity, mission kept.
        node.last_operator_activity = clock["now"] - 10.
        clock["now"] += .04
        node.tick(clock["now"])
        assert node.ledger.task("goto-chain")["state"] == "paused"
        assert node.transport.candidate["linear_m_s"] == 0.
        clock["now"] += 3.
        recover()
        assert node.ledger.task("goto-chain")["state"] == "running"
        # 2) depth stale mid-route: same pause/continue contract.
        transport._data["sensors"]["depth"].update(valid=False, age_s=10.)
        clock["now"] += .04
        node.tick(clock["now"])
        assert node.ledger.task("goto-chain")["state"] == "paused"
        assert node.last_stop["reason"] == "stale_depth"
        clock["now"] += 3.
        recover()
        assert node.ledger.task("goto-chain")["state"] == "running"
        # 3) destination reached: terminal, no further automatic revival.
        node.external_source.result = {"status": "STATUS_SUCCEEDED",
                                       "stamp_monotonic": clock["now"]}
        recover()
        assert node.ledger.task("goto-chain")["state"] == "succeeded"
        assert node.ledger.task() is None
        node.last_operator_activity = clock["now"] - 10.
        clock["now"] += .04
        node.tick(clock["now"])
        assert node.ledger.task() is None
        assert node._auto_resume is None
    finally:
        node.shutdown()


def test_transient_localization_fault_keeps_task_running(tmp_path, monkeypatch):
    """One stale pose sample zeroes motion but must not pause the mission."""
    node, transport, calls, clock = live_node(tmp_path, monkeypatch)
    try:
        assert node.submit_task(command("START"))["ok"]
        transport._data["localization"]["valid"] = False
        clock["now"] += .04
        node.tick(clock["now"])
        assert node.ledger.task("task-one")["state"] == "running"
        assert any(event["code"] == "input_fault_transient"
                   for event in node.events.recent(20))
        transport._data["localization"]["valid"] = True
        clock["now"] += .04
        node.tick(clock["now"])
        assert node.ledger.task("task-one")["state"] == "running"
        assert any(event["code"] == "input_fault_recovered"
                   for event in node.events.recent(20))
    finally:
        node.shutdown()


@pytest.mark.parametrize("recovers", [True, False])
def test_goto_keeps_goal_at_zero_during_localization_grace(tmp_path, monkeypatch, recovers):
    node, transport, calls, clock = live_node(tmp_path, monkeypatch)
    try:
        assert node.submit_task(command())["ok"]
        polls = []
        poll = node.external_source.poll

        def track_poll():
            polls.append(clock["now"])
            return poll()

        monkeypatch.setattr(node.external_source, "poll", track_poll)
        transport._data["localization"]["valid"] = False
        tick = node.tick(clock["now"])
        assert tick["decision"].linear_m_s == tick["decision"].angular_rad_s == 0.
        assert polls == []
        assert node.nav.state == "following"
        assert node.ledger.task()["state"] == "running"
        clock["now"] += .25 if recovers else 1.1
        refresh(node)
        transport._data["execution"]["command_source"] = "onboard_local"
        if not recovers:
            transport._data["localization"]["valid"] = False
        node.tick(clock["now"])
        assert node.ledger.task("task-one")["state"] == ("running" if recovers else "paused")
        assert bool(polls) == recovers
    finally:
        node.shutdown()


@pytest.mark.parametrize(("behind_value", "label"), [(100, "占用格"), (-1, "未知格")])
def test_blocked_start_with_open_space_ahead_reports_rear_cell_and_holds(
        tmp_path, monkeypatch, behind_value, label):
    # 场景按膨胀半径 0.45 m 校准（起点后 3 格=0.30 m 落在保护区内、前方 9 格净空），
    # 断言里的"膨胀半径 0.45 m"也来自这个值。仓库默认档 2026-11-29 起是 0.30，
    # 所以这里显式钉住，避免操作员调默认值时把这条契约测试带崩。
    settings = Config({"nav": {"inflate_m": 0.45},
                       "explore": {"exploration_controller": "legacy",
                                   "shared_core_enabled": True,
                                   "start_escape_autonomy": True}})
    node, transport, calls, clock = live_node(tmp_path, monkeypatch, settings)
    try:
        node.external_source.command = {"waiting": True}
        start = node.map.world_to_index(0., 0.)
        node.map.set(start[0] - 3, start[1], behind_value)
        assert all(node.map.is_free(start[0] + offset, start[1]) for offset in range(9))
        assert node.submit_task(command("START"))["ok"]
        for _ in range(3):
            clock["now"] += 1.
            refresh(node)
            transport._data["execution"]["command_source"] = "onboard_local"
            node.tick(clock["now"])
        assert node.exploration_state["state"] == "waiting_for_map_clearance"
        assert node.external_source.goals
        assert transport.owns_control()
        assert not any(action == "velocity" and (data["linear_m_s"] or data["angular_rad_s"])
                       for action, data in calls)
        events = [event for event in node.events.recent(20)
                  if event["code"] == "shared_frontier_start_blocked"]
        assert len(events) == 1
        assert "膨胀半径 0.45 m" in events[0]["message"]
        assert "最近%s距起点格中心 0.30 m" % label in events[0]["message"]
    finally:
        node.shutdown()


def test_exploration_rechecks_start_after_clearance_retry_limit(tmp_path, monkeypatch):
    settings = Config({"explore": {"exploration_controller": "legacy",
                                   "shared_core_enabled": True}})
    node, transport, _, clock = live_node(tmp_path, monkeypatch, settings)
    try:
        obstacle = node.map.world_to_index(-.25, .05)
        node.map.set(*obstacle, 100)
        assert node.submit_task(command("START"))["ok"]
        for _ in range(7):
            clock["now"] += 4.
            refresh(node)
            transport._data["execution"]["command_source"] = "onboard_local"
            node.tick(clock["now"])
        assert node._start_clearance_attempts == 5
        assert node.exploration_state["state"] == "waiting_for_map_clearance"
        assert node.ledger.task()["state"] == "running"

        node.map.set(*obstacle, 0)
        clock["now"] += 4.
        refresh(node)
        transport._data["execution"]["command_source"] = "onboard_local"
        node.tick(clock["now"])
        assert node.exploration_state["state"] == "active"
        assert node.nav.state == "following"
    finally:
        node.shutdown()


def test_lie_while_armed_auto_disarms_first(tmp_path, monkeypatch):
    """Clicking lie while enabled releases the execution lease, then lies down."""
    node, transport, calls, clock = live_node(tmp_path, monkeypatch)
    try:
        assert node.submit_task(command("START"))["ok"]
        assert transport.owns_control()
        posted = []
        monkeypatch.setattr(transport, "set_posture",
                            lambda action: posted.append(action) or (True, "ok"))
        ok, message = node.posture("lie")
        assert ok is True, message
        assert not transport.owns_control()
        assert any(action == "stop" for action, _ in calls)
        deadline = time.time() + 2.0
        while not posted and time.time() < deadline:
            time.sleep(.01)
        assert posted == ["lie"]
    finally:
        node.shutdown()


def test_manual_disarm_keeps_task_paused_without_another_enable_request(tmp_path, monkeypatch):
    node, transport, calls, clock = live_node(tmp_path, monkeypatch)
    try:
        assert node.submit_task(command("START"))["ok"]
        node.disarm()
        clock["now"] += 12.
        refresh(node)
        node.tick(clock["now"])
        assert node.ledger.task()["state"] == "paused"
        assert not transport.owns_control()
        assert sum(action == "prepare" for action, _ in calls) == 1
    finally:
        node.shutdown()


def test_config_api_switches_and_persists_onboard_algorithms(tmp_path):
    from host_ui.app.server import create_app
    settings = Config({"map": {"demo": False},
                       "record": {"enabled": False},
                       "explore": {"exploration_controller": "legacy",
                                   "shared_core_enabled": True}})
    settings.path = tmp_path / "config.json"
    node = OnboardNode(settings, tmp_path / "config-tasks.json")
    app = create_app(Config({"map": {"demo": False}, "record": {"enabled": False}}),
                     auto_connect=False)
    app.state.node = node
    endpoint = next(route.endpoint for route in app.routes
                    if getattr(route, "path", "") == "/api/config"
                    and "POST" in getattr(route, "methods", set()))
    try:
        from lite2_sim.onboard.__main__ import load_onboard_config

        for controller, shared, expected in (
                ("sim_ported", False, "sim_ported"), ("legacy", False, "host_baseline"),
                ("legacy", True, "unified_frontier_v1")):
            result = endpoint({"explore": {"exploration_controller": controller,
                                           "shared_core_enabled": shared}})
            assert result["ok"] and result["algorithm"] == expected
            assert load_onboard_config(settings.path).get("explore.exploration_controller") == controller
            assert load_onboard_config(settings.path).get("explore.shared_core_enabled") is shared
            assert node.nav.nav["exploration_controller"] == "legacy"
            assert node.nav.nav["shared_exploration_core_enabled"] is True

        node._set_exploration("paused", "")
        assert not endpoint({"explore": {"shared_core_enabled": False}})["ok"]
        assert node.exploration_snapshot()["algorithm"] == "unified_frontier_v1"
    finally:
        node.shutdown()


def test_live_start_is_not_gated_by_obstacle_state(tmp_path, monkeypatch):
    """Obstacle protection belongs to nonzero velocity, not task admission."""
    node, transport, calls, _ = live_node(
        tmp_path, monkeypatch, options={"require_obstacle_guard": True})
    try:
        transport._data["execution"]["obstacle_guard"] = {"calibrated": False}
        accepted = node.submit_task(command("START", task_id="uncalibrated",
                                            command_id="start-uncalibrated"))
        assert accepted["ok"] is True, accepted
        assert node.ledger.task("uncalibrated")["state"] == "running"
        assert node.exploration_state["state"] == "active"
        assert node._can_execute_navigation() is True
        transport.send_velocity(.3, 0.)
        candidate = transport.candidate
        assert candidate["linear_m_s"] == 0.
        assert candidate["zero_reason"] == "obstacle_calibration_missing"
        assert transport.owns_control() is True
        assert node.ledger.task("uncalibrated")["state"] == "running"

        # GOTO follows the same rule.
        assert node.submit_task(command("CANCEL", task_id="uncalibrated",
                                        command_id="cancel-uncalibrated"))["state"] == "cancelled"
        assert transport.owns_control()
        goto = node.submit_task(command("GOTO", task_id="goto-uncalibrated",
                                        command_id="goto-uncalibrated"))
        assert goto["ok"] is True, goto
        transport.send_velocity(.3, 0.)
        assert transport.candidate["zero_reason"] == "obstacle_calibration_missing"
        assert node.submit_task(command("CANCEL", task_id="goto-uncalibrated",
                                        command_id="cancel-goto"))["state"] == "cancelled"

        # Missing/stale observations only zero the nonzero command; the task,
        # arm and lease stay and motion resumes when observations return.
        assert transport.owns_control()
        transport._data["execution"]["obstacle_guard"] = {"calibrated": True,
                                                           "reason": "stale_observation"}
        started = node.submit_task(command("START", task_id="stale-observation",
                                           command_id="start-stale-observation"))
        assert started["ok"] is True, started
        assert node.ledger.task("stale-observation")["state"] == "running"
        assert node._can_execute_navigation() is True
        transport.send_velocity(.3, 0.)
        assert transport.candidate["linear_m_s"] == 0.
        assert transport.candidate["zero_reason"] == "obstacle_stale_observation"
        assert transport.owns_control() is True
    finally:
        node.shutdown()


def test_live_arm_is_not_blocked_by_obstacle_state(tmp_path, monkeypatch):
    """Enabling has no obstacle gate; the guard only applies to motion."""
    node, transport, calls, _ = live_node(
        tmp_path, monkeypatch, options={"require_obstacle_guard": True})
    try:
        assert node.disarm()[0]
        transport._data["execution"]["obstacle_guard"] = {"calibrated": False,
                                                           "reason": "no_observation"}
        assert node.arm()[0]
        assert transport.owns_control() is True
    finally:
        node.shutdown()


def test_live_bridge_keeps_signed_manual_reverse_and_clamps_navigation_reverse(tmp_path, monkeypatch):
    node, transport, calls, _ = live_node(tmp_path, monkeypatch)
    try:
        transport.authorization = lambda: True
        transport.options["limits"]["max_reverse_m_s"] = .5
        transport.send_velocity(-.8, 0.)
        assert calls[-1][0] == "velocity"
        assert calls[-1][1]["linear_m_s"] == 0.

        transport.reverse_authorization = lambda: True
        transport.send_velocity(-.8, 0.)
        assert calls[-1][1]["linear_m_s"] == -.5

        transport.authorization = lambda: False
        transport.send_velocity(-.2, 0.)
        assert calls[-1][1]["linear_m_s"] == 0.
    finally:
        node.shutdown()


def test_shadow_start_stays_available_without_obstacle_calibration(tmp_path):
    """Shadow mode has no motion output, so only its candidate must stay zeroed."""
    node = prepared_node(tmp_path)
    node.transport.options["require_obstacle_guard"] = True
    node.transport._data["execution"]["obstacle_guard"] = {"calibrated": False}
    try:
        assert node.submit_task(command("START"))["ok"] is True
        assert node.exploration_state["state"] == "active"
        node.transport.send_velocity(.3, 0.)
        candidate = node.transport.candidate
        assert candidate["linear_m_s"] == 0.
        assert candidate["zero_reason"] == "obstacle_calibration_missing"
        assert candidate["motion_output_enabled"] is False
    finally:
        node.shutdown()


def test_ros_task_ingress_accepts_start_and_activates_exploration(tmp_path):
    node = prepared_node(tmp_path)
    try:
        node.transport.task_callback = node.submit_task
        payload = command("START", task_id="shadow-start", command_id="shadow-start-command")
        node.transport.ingest(dict(schema="lite2-onboard-ipc-v1", type="task", data=payload,
                                   sequence=100, session_id="test",
                                   received_monotonic_s=time.monotonic()))
        assert node.ledger.task("shadow-start")["kind"] == "START"
        assert node.ledger.task("shadow-start")["state"] == "running"
        assert node.exploration_state["state"] == "active"
    finally:
        node.shutdown()


def test_ros_task_ingress_dispatches_to_shared_mission_state_machine(tmp_path):
    node = prepared_node(tmp_path)
    node.transport.task_callback = node.submit_task
    payload = command()
    node.transport.ingest(dict(schema="lite2-onboard-ipc-v1", type="task", data=payload,
                               sequence=100, session_id="test", received_monotonic_s=time.monotonic()))
    assert node.ledger.task("task-one")["state"] == "running"


@pytest.mark.parametrize("public_rgb", [False, True])
def test_ros_detection_ingress_confirms_and_records_rescue_target(
        tmp_path, public_rgb, monkeypatch, record_property):
    node = prepared_node(tmp_path, Config({"explore": {"shared_core_enabled": True}}))
    for y in range(node.map.height):
        for x in range(48, node.map.width):
            node.map.set(x, y, 255)
    node.transport.task_callback = node.submit_task
    node.transport.detection_callback = node.receive_detection
    assert node.submit_task(command("START", task_id="rescue-task", command_id="rescue-start"))["ok"]
    stamp = time.monotonic()
    refresh(node, stamp)
    node.tick(stamp + .04)
    before_report = node.transport.candidate
    assert before_report["linear_m_s"] > 0.
    assert before_report["motion_output_enabled"] is False
    if public_rgb:
        artifact = Path(__file__).resolve().parents[2] / "research/rescue_vision/results/public_rgb_closed_loop.json"
        if not artifact.is_file():
            pytest.skip("generate the public RGB detector replay first")
        replay = json.loads(artifact.read_text(encoding="utf-8"))
        assert replay["detector_executed"]
        frames = replay["detection_frames"]
        assert len(frames) == 3
    for sequence in range(3):
        stamp = time.monotonic()
        refresh(node, stamp)
        payload = dict(timestamp_s=stamp - (2 - sequence) * .01, image_valid=True, depth_valid=True,
                localization_valid=True, source="synthetic_replay", image_reference="fixture.jpg",
                source_camera="front", detections=[dict(
                    label="soccer_ball", confidence=.9, xyz_map=[1., 2., 0.])])
        if public_rgb:
            payload = dict(frames[sequence], source="public_rgb_synthetic_depth_tf",
                           image_reference=replay["rgb_frames"][sequence])
        node.transport.ingest(dict(schema="lite2-onboard-ipc-v1", type="detection", data=payload,
            sequence=200 + sequence, session_id="test", received_monotonic_s=stamp))
        assert node.flush_detections(1.0)
        node.tick(stamp + .04)
    assert len(node.rescue_mission.results) == 1
    assert node.rescue_mission.results[0]["target_id"] == "target-001"
    assert node.rescue_mission.state in ("perceiving", "navigating")
    target_records = node.ledger.target_records("rescue-task")
    assert len(target_records) == 1
    assert target_records[0]["report_count"] == 1
    assert target_records[0]["localization_status"] == "LOCATED"
    assert target_records[0]["stage_id"] == "S0"
    assert target_records[0]["type"] == "TargetReported"
    assert target_records[0]["image_reference"] == (replay["rgb_frames"][-1] if public_rgb else "fixture.jpg")
    assert target_records[0]["image_camera"] == payload["source_camera"]
    assert target_records[0]["image_timestamp_s"] == target_records[0]["location_timestamp_s"]
    stamp = time.monotonic()
    refresh(node, stamp)
    node.transport.ingest(dict(schema="lite2-onboard-ipc-v1", type="detection", data=payload,
        sequence=203, session_id="test", received_monotonic_s=stamp))
    assert node.flush_detections(1.)
    node.tick(stamp + .04)
    assert node.nav.state in ("following", "aligning")
    assert node.transport.candidate["linear_m_s"] > 0.
    assert node.transport.candidate["motion_output_enabled"] is False
    after_report = node.transport.candidate
    assert node.ledger.task("rescue-task")["state"] == "running"
    assert MissionLedger(tmp_path / "tasks.json").target_records("rescue-task") == target_records
    # Advance the task clock without injecting a replacement camera frame.
    later = time.monotonic() + 3.
    with monkeypatch.context() as clock:
        clock.setattr(time, "monotonic", lambda: later)
        refresh(node, later)
        node.tick(later)
    assert node.rescue_mission.target_states["target-001"]["state"] == "LOST"
    assert node.ledger.target_records("rescue-task") == target_records
    # Feed back a point-model pose integrated from shadow output.
    goal = node.nav.snapshot().goal
    assert goal is not None
    grid = node.map
    x = y = heading = 0.
    distance = 0.
    dt = .1
    for step in range(1, 401):
        now = later + step * dt
        with monkeypatch.context() as clock:
            clock.setattr(time, "monotonic", lambda: now)
            refresh(node, now)
            node.transport._data["localization"].update(x=x, y=y, yaw_deg=math.degrees(heading))
            node._on_frame(Frame("onboard_ros", now, (x, y, 0.),
                (0., 0., math.degrees(heading)),
                velocity_body=(node.transport.candidate["linear_m_s"], 0., 0.), basic=6))
            node.tick(now)
        if node.exploration_state["goals_visited"] == 1:
            break
        candidate = node.transport.candidate
        assert candidate["motion_output_enabled"] is False
        assert node.nav.state == "arrived" or candidate["linear_m_s"] or candidate["angular_rad_s"], (
            step, node.nav.state, node.nav.snapshot().message, candidate.get("zero_reason"))
        advance = candidate["linear_m_s"] * dt
        turn = candidate["angular_rad_s"] * dt
        x += advance * math.cos(heading + turn / 2)
        y += advance * math.sin(heading + turn / 2)
        heading += turn
        distance += abs(advance)
        assert grid.at(*grid.world_to_index(x, y)) == 0
    assert node.exploration_state["goals_visited"] == 1, (goal, x, y, node.exploration_state["message"],
        node.nav.state, node.transport.candidate, node.ledger.task("rescue-task")["state"])
    assert distance > 0.
    arrival_s = now
    # Closed-map confirmation preserves a running mission and its rescue records.
    for row in range(grid.height):
        for column in range(grid.width):
            edge = column in (0, grid.width - 1) or row in (0, grid.height - 1)
            grid.set(column, row, 100 if edge else 0)
    for revision in range(100, 116):
        elapsed = .1 + revision - 100
        now = arrival_s + elapsed
        grid.source_stamp = revision
        with monkeypatch.context() as clock:
            clock.setattr(time, "monotonic", lambda: now)
            refresh(node, now)
            node.transport._data["localization"].update(x=x, y=y, yaw_deg=math.degrees(heading))
            node.tick(now)
        if node.exploration_state["shared_core"]["status"] == "map_complete":
            break
    assert node.exploration_state["shared_core"]["status"] == "map_complete"
    assert node.exploration_state["goals_visited"] == 1
    assert node.ledger.task("rescue-task")["state"] == "running"
    assert node.submit_task(command("CANCEL", task_id="rescue-task", command_id="rescue-stop"))["ok"]
    reopened = MissionLedger(tmp_path / "tasks.json")
    assert reopened.task("rescue-task")["state"] == "cancelled"
    assert reopened.target_records("rescue-task") == target_records
    record_property("rescue_replay_result", json.dumps(dict(
        rgb_source=payload["source"], map_depth_tf_and_motion="synthetic",
        motion_output_enabled=False,
        before_report=[before_report["linear_m_s"], before_report["angular_rad_s"]],
        after_report=[after_report["linear_m_s"], after_report["angular_rad_s"]],
        integrated_distance_m=distance, arrival_steps=step, final_pose=[x, y, math.degrees(heading)],
        frontier_status=node.exploration_state["shared_core"]["status"],
        ledger_task_state=reopened.task("rescue-task")["state"],
        target=target_records[0]), ensure_ascii=False, allow_nan=False))


@pytest.mark.parametrize("stage", ["ramp", "tunnel"])
def test_unlocated_suspect_and_bad_vision_payload_never_cancel_navigation(tmp_path, stage):
    node = prepared_node(tmp_path)
    node._stage_ids = [stage]
    for y in range(node.map.height):
        for x in range(48, node.map.width):
            node.map.set(x, y, 255)
    refresh(node)
    assert node.submit_task(command("START", task_id="vision-safety", command_id="start"))["ok"]
    now = time.monotonic()
    refresh(node, now)
    node.tick(now + .04)
    nav_state = node.nav.state
    assert nav_state in ("following", "aligning")
    node.receive_detection(dict(timestamp_s=now, source_camera="front", image_valid=True,
        depth_valid=False, localization_valid=False, detections=[dict(label="sports_ball",
            confidence=.9, track_id="temporary", bbox_xyxy=[1., 1., 8., 8.])]))
    assert node.flush_detections(1.)
    assert node.nav.state == nav_state
    before = dict(node.transport.candidate)
    assert node.task_snapshot()["last_reobserve"] is None
    node.receive_detection(dict(timestamp_s=now + .1, source_camera="front", image_valid=True,
        depth_valid=False, localization_valid=False, detections=[dict(label="sports_ball",
            confidence=.9, track_id="temporary", bbox_xyxy=[1., 1., 8., 8.])]))
    assert node.flush_detections(1.)
    observation = node.task_snapshot()["last_reobserve"]
    assert observation["stage_id"] == stage and observation["outcome"] == "deferred"
    assert node.ledger.task()["state"] == "running"
    assert node.nav.state == nav_state and node.transport.candidate == before
    node.receive_detection(dict(timestamp_s=float("nan"), image_valid=True, detections=[]))
    assert node.flush_detections(1.)
    assert node._vision_errors == 1
    now = time.monotonic()
    refresh(node, now)
    node.tick(now + .04)
    assert node.nav.state in ("following", "aligning")


def test_stable_h_finish_marker_completes_exploration(tmp_path):
    settings = Config({"map": {"demo": False},
                       "onboard": {"finish_marker": {"min_frames": 2,
                                                     "min_goals": 0,
                                                     "min_distance_m": 0.0}}})
    node = prepared_node(tmp_path, settings)
    try:
        assert node.submit_task(command("START", task_id="finish-task",
                                        command_id="finish-start"))["ok"]
        now = time.monotonic()
        for index in range(2):
            node.receive_detection(dict(timestamp_s=now + index * .1,
                image_valid=True, localization_valid=True,
                detections=[dict(label="H", confidence=.9,
                                 bbox_xyxy=[10., 10., 80., 80.])]))
            assert node.flush_detections(1.)
        task = node.ledger.task("finish-task")
        assert task["state"] == "succeeded"
        assert task["result"] == "finish_marker_detected"
        assert node.exploration_state["state"] == "completed"
        assert any(event["code"] == "exploration_complete"
                   for event in node.events.recent(20))
        # Reaching the destination is terminal: no later tick revives it.
        later = time.monotonic() + 5.
        refresh(node, later)
        node.tick(later)
        assert node.ledger.task("finish-task")["state"] == "succeeded"
        assert node.ledger.task() is None
        assert node._auto_resume is None
        assert not any(event["code"] == "task_auto_resumed"
                       for event in node.events.recent(60))
    finally:
        node.shutdown()


def h_frame(stamp, **overrides):
    payload = dict(timestamp_s=stamp, image_valid=True, localization_valid=True,
                   detections=[dict(label="H", confidence=.9,
                                    bbox_xyxy=[10., 10., 80., 80.])])
    payload.update(overrides)
    return payload


def test_finish_marker_near_start_does_not_complete(tmp_path):
    """起点与终点同为 H：未完成探索目标前，起点看到的 H 不得结束任务。"""
    settings = Config({"map": {"demo": False},
                       "onboard": {"finish_marker": {"min_frames": 1}}})
    node = prepared_node(tmp_path, settings)
    try:
        assert node.submit_task(command("START", task_id="finish-task",
                                        command_id="finish-start"))["ok"]
        node.receive_detection(h_frame(time.monotonic()))
        assert node.flush_detections(1.)
        assert node.ledger.task("finish-task")["state"] == "running"
        assert node.exploration_state["state"] != "completed"
        assert node._finish_marker_hits == 0
        assert any(event["code"] == "finish_marker_gated"
                   and event["detail"]["reason"] == "no_goals"
                   for event in node.events.recent(10))
    finally:
        node.shutdown()


def test_finish_marker_requires_valid_image(tmp_path):
    settings = Config({"map": {"demo": False},
                       "onboard": {"finish_marker": {"min_frames": 1}}})
    node = prepared_node(tmp_path, settings)
    try:
        assert node.submit_task(command("START", task_id="finish-task",
                                        command_id="finish-start"))["ok"]
        node.exploration_state["goals_visited"] = 1
        node.receive_detection(h_frame(time.monotonic(), image_valid=False))
        assert node.flush_detections(1.)
        assert node.ledger.task("finish-task")["state"] == "running"
        assert any(event["code"] == "finish_marker_gated"
                   and event["detail"]["reason"] == "image"
                   for event in node.events.recent(10))
    finally:
        node.shutdown()


def test_finish_marker_requires_localization(tmp_path):
    settings = Config({"map": {"demo": False},
                       "onboard": {"finish_marker": {"min_frames": 1}}})
    node = prepared_node(tmp_path, settings)
    try:
        assert node.submit_task(command("START", task_id="finish-task",
                                        command_id="finish-start"))["ok"]
        node.exploration_state["goals_visited"] = 1
        node.receive_detection(h_frame(time.monotonic(), localization_valid=False))
        assert node.flush_detections(1.)
        assert node.ledger.task("finish-task")["state"] == "running"
        assert any(event["code"] == "finish_marker_gated"
                   and event["detail"]["reason"] == "localization"
                   for event in node.events.recent(10))
    finally:
        node.shutdown()


def test_finish_marker_too_close_to_start_then_completes_after_moving(tmp_path):
    settings = Config({"map": {"demo": False},
                       "onboard": {"finish_marker": {"min_frames": 2}}})
    node = prepared_node(tmp_path, settings)
    try:
        assert node.submit_task(command("START", task_id="finish-task",
                                        command_id="finish-start"))["ok"]
        assert node._exploration_start_pose is not None
        node.exploration_state["goals_visited"] = 1
        now = time.monotonic()
        for index in range(2):
            node.receive_detection(h_frame(now + index * .1))
            assert node.flush_detections(1.)
        assert node.ledger.task("finish-task")["state"] == "running"
        assert node._finish_marker_hits == 0
        assert any(event["code"] == "finish_marker_gated"
                   and event["detail"]["reason"] == "too_close"
                   for event in node.events.recent(10))
        node.transport._data["localization"].update(x=2.5)
        for index in range(2):
            node.receive_detection(h_frame(now + .5 + index * .1))
            assert node.flush_detections(1.)
        task = node.ledger.task("finish-task")
        assert task["state"] == "succeeded"
        assert task["result"] == "finish_marker_detected"
    finally:
        node.shutdown()


@pytest.mark.parametrize("outcome", ["timeout", "success", "feedback_error"])
def test_runtime_approved_observation_outcomes(tmp_path, outcome):
    node = prepared_node(tmp_path)
    feedback = {"approved": True}
    node._observation_feedback = lambda stage_id: feedback
    node._observation_limit = 1
    for y in range(node.map.height):
        for x in range(48, node.map.width):
            node.map.set(x, y, 255)
    assert node.submit_task(command("START"))["ok"]
    now = time.monotonic()
    for stamp in (now, now + .1):
        node.receive_detection(dict(timestamp_s=stamp, image_valid=True,
            detections=[dict(label="ball", confidence=.9, track_id="one", pixel=[10., 10.])]))
        assert node.flush_detections()
    assert node.ledger.task()["state"] == "paused"
    assert node.transport.candidate["linear_m_s"] == 0.
    _, observation = node._active_observation
    while time.monotonic() <= observation.requested_s:
        time.sleep(.001)
    approved_at = time.monotonic()
    feedback.update(stationary=True, feedback_s=approved_at)
    node._tick_observation(approved_at, None)
    assert observation.state == "observing"
    if outcome == "feedback_error":
        def failing_feedback(stage_id):
            raise RuntimeError("executor disconnected")
        node._observation_feedback = failing_feedback
        stamp = time.monotonic()
        refresh(node, stamp)
        node.tick(stamp)
        assert node.last_reobserve["reason"] == "observation_approval_missing"
        assert node.ledger.task()["state"] == "paused"
        assert node.transport.candidate["linear_m_s"] == node.transport.candidate["angular_rad_s"] == 0.
        return
    if outcome == "success":
        for age in (.2, 0.):
            capture = time.monotonic()
            refresh(node, capture)
            feedback["feedback_s"] = capture
            node.receive_detection(dict(timestamp_s=now + .2, image_valid=True,
                received_monotonic_s=capture, source_age_at_ingress_s=age,
                localization_valid=True, detections=[dict(label="ball", confidence=.9,
                    track_id="one", pixel=[10., 10.], xyz_map=[1., 2., 0.])]))
            assert node.flush_detections()
            if age:
                assert node.ledger.task()["state"] == "paused"
                assert node.ledger.target_records("task-one") == []
        assert node.last_reobserve["reason"] == "target_reobserved"
        assert node.ledger.task()["state"] == "running"
        assert len(node.ledger.target_records("task-one")) == 1
        return
    timeout = approved_at + 2.1
    feedback["feedback_s"] = timeout
    refresh(node)
    node._tick_observation(timeout, None)
    assert node.last_reobserve["reason"] == "observation_timeout"
    assert node.ledger.task()["state"] == "running"
    for stamp in (now + .3, now + .4):
        node.receive_detection(dict(timestamp_s=stamp, image_valid=True,
            detections=[dict(label="ball", confidence=.9, track_id="two", pixel=[120., 120.])]))
        assert node.flush_detections()
    assert node.last_reobserve["reason"] == "observation_limit_reached"
    assert node.ledger.task()["state"] == "running"


def test_shadow_reobserve_timeout_resumes_exploration_via_task_commands(tmp_path):
    from lite2_sim.onboard.rescue_observation import StationaryObservation

    node = prepared_node(tmp_path)
    for y in range(node.map.height):
        for x in range(48, node.map.width):
            node.map.set(x, y, 255)
    assert node.submit_task(command("START"))["ok"]
    now = time.monotonic()
    refresh(node, now)
    node.tick(now + .04)
    assert node.nav.state in ("following", "aligning")
    previous_memory = node.explorer.suppressed.copy()

    observation = StationaryObservation(now)
    assert node.submit_task(command("PAUSE", command_id="observation-pause"))["ok"]
    candidate = node.transport.candidate
    assert candidate["linear_m_s"] == candidate["angular_rad_s"] == 0.
    assert candidate["motion_output_enabled"] is False
    assert node.last_stop["sdk_stop_confirmed"] is False
    assert observation.advance(now + .1, approved=True, stationary=False) == "waiting_for_stop"
    # Replay executor fixture. A zero shadow candidate is not a stop acknowledgement.
    assert observation.advance(now + .2, approved=True, stationary=True,
                               feedback_s=now + .19) == "observing"
    assert observation.advance(now + 2.3, approved=True, stationary=True,
                               feedback_s=now + 2.29) == "finished"
    assert observation.reason == "observation_timeout"
    assert node.ledger.task()["state"] == "paused"
    refresh(node)
    assert node.submit_task(command("RESUME", command_id="observation-resume"))["ok"]
    resumed = time.monotonic()
    refresh(node, resumed)
    node.tick(resumed + .04)
    assert node.ledger.task()["state"] == "running"
    assert node.explorer.suppressed == previous_memory
    assert node.nav.state in ("following", "aligning")


def test_stationary_observation_requires_new_feedback_and_times_out():
    from lite2_sim.onboard.rescue_observation import StationaryObservation

    observation = StationaryObservation(1.)
    assert observation.advance(1.1, approved=True, stationary=True,
                               feedback_s=1.) == "waiting_for_stop"
    assert observation.advance(1.2, approved=True, stationary=True,
                               feedback_s=1.15) == "observing"
    assert observation.advance(1.3, approved=True, stationary=True,
                               feedback_s=1.25, evidence_s=1.1) == "observing"
    assert observation.advance(3.3, approved=True, stationary=True,
                               feedback_s=3.25) == "finished"
    assert observation.reason == "observation_timeout"
    stalled = StationaryObservation(1.)
    assert stalled.advance(2., approved=True, stationary=False) == "finished"
    assert stalled.reason == "stop_ack_timeout"


def test_vision_worker_discards_frames_past_total_age_budget(tmp_path):
    node = prepared_node(tmp_path)
    for y in range(node.map.height):
        for x in range(48, node.map.width):
            node.map.set(x, y, 255)
    assert node.submit_task(command("START"))["ok"]
    now = time.monotonic()
    node.receive_detection(dict(timestamp_s=now, image_valid=True,
        received_monotonic_s=now - .3, source_age_at_ingress_s=.3,
        detections=[dict(label="ball", confidence=.9)]))
    assert node.flush_detections()
    assert node.victim_tracker.snapshot() == []
    assert node.task_snapshot()["vision_worker"]["dropped"] == 1


def test_rescue_configuration_controls_confirmation_and_filters_decoys(tmp_path):
    settings = config()
    settings.set("onboard.vision.min_frames", 2)
    node = prepared_node(tmp_path, settings)
    for y in range(node.map.height):
        for x in range(48, node.map.width):
            node.map.set(x, y, 255)
    assert node.submit_task(command("START"))["ok"]
    now = time.monotonic()
    for index in range(2):
        node.receive_detection(dict(timestamp_s=now + .1 * index, image_valid=True,
            localization_valid=True, detections=[
                dict(label="rock", confidence=.99, xyz_map=[2., 0., 0.]),
                dict(label="ball", confidence=.9, xyz_map=[1., 0., 0.])]))
        assert node.flush_detections()
    assert len(node.victim_tracker.snapshot()) == 1
    records = node.ledger.target_records("task-one")
    assert len(records) == 1 and records[0]["confirming_frames"] == 2


def test_cancelled_rescue_can_restart_without_old_target_evidence(tmp_path):
    node = prepared_node(tmp_path)
    for y in range(node.map.height):
        for x in range(48, node.map.width):
            node.map.set(x, y, 255)
    assert node.submit_task(command("START"))["ok"]
    node.receive_detection(dict(timestamp_s=time.monotonic(), image_valid=True,
        localization_valid=True, detections=[dict(label="ball", confidence=.9, xyz_map=[1., 2., 0.])]))
    assert node.flush_detections()
    assert len(node.victim_tracker.snapshot()) == 1
    assert node.submit_task(command("CANCEL", command_id="cancel-first"))["ok"]
    refresh(node)
    assert node.submit_task(command("START", task_id="second", command_id="start-second"))["ok"]
    assert node.victim_tracker.snapshot() == []
    assert node.rescue_mission.target_states == {}
    assert node.ledger.target_records("second") == []


def test_ros_heartbeat_refreshes_operator_lease(tmp_path):
    node = prepared_node(tmp_path)
    node.last_operator_activity = time.monotonic() - 10.
    node.transport.heartbeat_callback = node.note_operator_activity
    node.transport.ingest(dict(schema="lite2-onboard-ipc-v1", type="heartbeat", data={},
                               sequence=100, session_id="test", received_monotonic_s=time.monotonic()))
    assert node.last_operator_activity > time.monotonic() - 1.


def test_task_duplicate_does_not_replan_and_pause_resume_cancel(tmp_path):
    node = prepared_node(tmp_path)
    request = command()
    assert node.submit_task(request)["ok"]
    planned = node.nav.snapshot().planned_at
    assert node.submit_task(request)["duplicate"]
    assert node.submit_task(command(command_id="again"))["duplicate"]
    assert node.nav.snapshot().planned_at == planned
    paused = node.submit_task(command("PAUSE", command_id="pause"))
    assert paused["state"] == "paused"
    assert paused["stop"]["sdk_stop_confirmed"] is False
    assert node.transport.candidate["linear_m_s"] == 0.
    refresh(node)
    assert node.submit_task(command("RESUME", command_id="resume"))["state"] == "running"
    assert node.submit_task(command("CANCEL", command_id="cancel"))["state"] == "cancelled"
    assert node.ledger.task() is None


def test_exploration_pause_preserves_failure_memory_on_resume(tmp_path):
    node = prepared_node(tmp_path)
    assert node.submit_task(command("START"))["ok"]
    node.explorer.blacklist(1., 0., "blocked", time.monotonic())
    memory = list(node.explorer.suppressed)
    node.submit_task(command("PAUSE", command_id="pause"))
    assert node.exploration_state["state"] == "paused"
    refresh(node)
    assert node.submit_task(command("RESUME", command_id="resume"))["ok"]
    assert node.explorer.suppressed == memory


def test_paused_exploration_keeps_memory_during_sensor_fault(tmp_path):
    node = prepared_node(tmp_path)
    assert node.submit_task(command("START"))["ok"]
    node.explorer.blacklist(1., 0., "blocked", time.monotonic())
    memory = list(node.explorer.suppressed)
    node.submit_task(command("PAUSE", command_id="pause"))
    node.transport._data["localization"]["map_correction_valid"] = False
    node.tick()
    assert node.exploration_state["state"] == "paused"
    refresh(node)
    assert node.submit_task(command("RESUME", command_id="resume"))["ok"]
    assert node.explorer.suppressed == memory


def test_operator_lease_expiry_and_recovery_are_logged_once(tmp_path):
    node = prepared_node(tmp_path)
    node.operator_id = 1
    node.last_operator_activity = time.monotonic() - 10.
    node.tick()
    expired = [e for e in node.events.recent(50) if e["code"] == "operator_lease_expired"]
    assert len(expired) == 1
    assert "已 10.0 s 未收到控制台心跳" in expired[0]["message"]
    assert "operator_link_timeout" in expired[0]["message"]
    assert expired[0]["detail"]["timeout_s"] == 2.5
    assert expired[0]["detail"]["operator_id"] == 1
    node.tick()
    assert len([e for e in node.events.recent(50)
                if e["code"] == "operator_lease_expired"]) == 1
    node.note_operator_activity()
    node.tick()
    restored = [e for e in node.events.recent(50) if e["code"] == "operator_lease_restored"]
    assert len(restored) == 1
    assert "操控租约恢复" in restored[0]["message"]


def test_operator_timeout_stop_event_is_readable(tmp_path):
    node = prepared_node(tmp_path)
    assert node.submit_task(command("START"))["ok"]
    node.last_operator_activity = time.monotonic() - 10.
    node.tick()
    assert node.last_stop["reason"] == "operator_link_timeout"
    assert "操控租约超时" in node.last_stop["reason_text"]
    assert "10.0 s" in node.last_stop["reason_text"]
    stops = [e for e in node.events.recent(50) if e["code"] == "stop"]
    assert stops
    assert "操控租约超时" in stops[-1]["message"]
    assert "已 10.0 s 未收到控制台心跳" in stops[-1]["message"]
    assert "operator_link_timeout" in stops[-1]["message"]


def test_network_timeout_stops_even_when_require_operator_is_disabled(tmp_path,
                                                                     monkeypatch):
    # One virtual clock for the whole test: mixing the real clock with a
    # monkeypatched one lets the auto-resume retry deadline depend on how long
    # the preceding assertions took.
    clock = {"now": 100.0}
    monkeypatch.setattr(time, "monotonic", lambda: clock["now"])
    node = prepared_node(tmp_path)
    try:
        assert node.submit_task(command())["ok"]
        node.config.update({"safety": {"require_operator": False}})
        node.last_operator_activity = clock["now"] - 20.
        node.tick()
        assert node.ledger.task()["state"] == "paused"
        assert node.last_stop["reason"] == "operator_link_timeout"
        assert node.transport.candidate["linear_m_s"] == 0.
        # A transient network loss pauses the task but must not end it: once the
        # lease is fresh again the same mission continues without a manual RESUME.
        clock["now"] += 3.
        refresh(node, clock["now"])
        node.tick(clock["now"])
        assert node.ledger.task()["state"] == "running"
        assert any(event["code"] == "task_auto_resumed"
                   for event in node.events.recent(50))
    finally:
        node.shutdown()


def test_operator_lease_newer_than_tick_clock_is_not_stale():
    """A lease refreshed after the caller sampled its clock is fresher, not stale.

    The control tick samples `now` before it acquires the mission lock; the
    START handler refreshes the lease while holding that lock. Comparing the two
    yields a negative age, which used to be reported as operator_link_timeout.
    """
    node = object.__new__(OnboardNode)
    node.motion_output_enabled = True
    node.operator_id = 1
    node.config = Config({"safety": {"nav_operator_timeout_s": 1.5}})
    node.last_operator_activity = 100.5
    assert node._operator_stale(100.46) is False   # clock sampled 40 ms earlier
    assert node._operator_stale(101.0) is False    # 0.5 s of activity
    assert node._operator_stale(102.5) is True     # 2.0 s without activity
    node.last_operator_activity = 0.0
    assert node._operator_stale(102.5) is True     # never refreshed
    node.last_operator_activity = 100.5
    node.operator_id = None
    assert node._operator_stale(100.5) is True     # execute mode needs an operator


def test_control_tick_samples_clock_only_after_mission_lock(tmp_path):
    """START holding the lock and refreshing the lease must not trip a timeout."""
    node = prepared_node(tmp_path)
    assert node.submit_task(command("START"))["ok"]
    node.last_operator_activity = time.monotonic() - 10.
    holding, release = threading.Event(), threading.Event()

    def hold_lock_then_refresh():
        with node._mission_lock:
            holding.set()
            assert release.wait(5.)
            node.note_operator_activity()

    worker = threading.Thread(target=hold_lock_then_refresh, daemon=True)
    worker.start()
    assert holding.wait(5.)
    tick = threading.Thread(target=node.tick, daemon=True)
    tick.start()
    time.sleep(.1)          # the tick is now blocked on the mission lock
    release.set()
    tick.join(5.)
    worker.join(5.)
    try:
        assert node.last_stop.get("reason") != "operator_link_timeout"
        assert node.ledger.task("task-one")["state"] in ("accepted", "running")
    finally:
        node.shutdown()


def test_running_exploration_waits_and_recovers_after_stale_lidar(tmp_path, monkeypatch):
    node = prepared_node(tmp_path)
    for y in range(node.map.height):
        for x in range(48, node.map.width):
            node.map.set(x, y, 255)
    try:
        assert node.submit_task(command("START"))["ok"]
        now = time.monotonic()
        refresh(node, now)
        node.tick(now + .04)
        assert node.nav.state in ("following", "aligning")
        node.transport._data["sensors"]["lidar"]["age_s"] = 10.
        node.tick(now + .08)
        assert node.ledger.task("task-one")["state"] == "running"
        assert node.exploration_state["state"] == "active"
        assert "stale_lidar" in node.exploration_state["message"]
        candidate = node.transport.candidate
        assert candidate["linear_m_s"] == candidate["angular_rad_s"] == 0.
        now += 12.
        monkeypatch.setattr(time, "monotonic", lambda: now)
        refresh(node, now)
        node.tick(now)
        assert node.ledger.task("task-one")["state"] == "running"
        assert node.nav.state in ("following", "aligning")
    finally:
        node.shutdown()


@pytest.mark.parametrize(("fault", "expected_task", "expected_exploration"), [
    ("estop", "paused", "paused"),
    ("link", "running", "active"),
    ("operator_link_timeout", "paused", "paused"),
])
def test_running_exploration_stops_on_safety_fault(tmp_path, fault, expected_task,
                                                   expected_exploration):
    node = prepared_node(tmp_path)
    for y in range(node.map.height):
        for x in range(48, node.map.width):
            node.map.set(x, y, 255)
    try:
        assert node.submit_task(command("START"))["ok"]
        now = time.monotonic()
        refresh(node, now)
        node.tick(now + .04)
        if fault == "estop":
            node.safety.engage_estop("test")
        elif fault == "link":
            node.transport._connected = False
        else:
            node.last_operator_activity = now - 10.
        node.tick(now + .08)
        assert node.ledger.task("task-one")["state"] == expected_task
        assert node.exploration_state["state"] == expected_exploration
        candidate = node.transport.candidate
        assert candidate["linear_m_s"] == candidate["angular_rad_s"] == 0.
        if fault == "estop":
            # Safety latches stay manual: never arm an automatic continue.
            assert node._auto_resume is None
        elif fault == "operator_link_timeout":
            # Transient console loss keeps the mission for automatic continue.
            assert node._auto_resume is not None
    finally:
        node.shutdown()


@pytest.mark.parametrize("fault", ["stale_lidar", "stale_depth", "stale_execution", "stale_correction"])
def test_fresh_vendor_state_cannot_bypass_other_input_freshness(tmp_path, fault):
    node = prepared_node(tmp_path)
    if fault.startswith("stale_") and fault.split("_")[1] in ("lidar", "depth"):
        node.transport._data["sensors"][fault.split("_")[1]]["age_s"] = 10.
    elif fault == "stale_execution":
        node.transport._data["execution"]["received_monotonic_s"] -= 10.
    else:
        node.transport._data["localization"]["map_correction_valid"] = False
    node.transport.send_velocity(.3, .1)
    candidate = node.transport.candidate
    assert candidate["linear_m_s"] == candidate["angular_rad_s"] == 0.
    assert candidate["zero_reason"]
    assert candidate["motion_output_enabled"] is False


def test_exact_tf_with_unverified_map_correction_is_rejected(tmp_path):
    node = prepared_node(tmp_path)
    node.transport._data["localization"]["map_correction_valid"] = False
    assert node.map_pose() is None
    assert node.submit_task(command())["message"] == "localization_invalid"


def test_fresh_graph_activity_keeps_accepted_correction_valid_after_eight_seconds(tmp_path):
    node = prepared_node(tmp_path)
    node.transport._data["localization"]["map_correction_age_s"] = 10.

    status = node.transport.status()

    assert status["localization"]["valid"] is True
    assert status["localization"]["map_correction_age_s"] > 8.


def test_shadow_candidate_has_finite_lease_and_no_sdk_authority(tmp_path):
    node = prepared_node(tmp_path)
    node.transport.send_velocity(.3, .1)
    candidate = node.transport.candidate
    assert candidate["linear_m_s"] == pytest.approx(.3)
    assert candidate["shadow"] is True
    assert candidate["motion_output_enabled"] is False
    assert candidate["authority"] == "shadow_no_sdk"
    assert candidate["valid_until_monotonic_s"] - candidate["created_monotonic_s"] <= .25
    assert node.arm()[0] is False
    assert node.posture("stand")[0] is False
    assert node.set_teleop(.2, .1, True)[0] is False


def test_partial_task_operation_exception_clears_previous_candidate(tmp_path, monkeypatch):
    node = prepared_node(tmp_path)
    node.transport.send_velocity(.2, 0.)
    def broken(kind, request):
        node.safety.set_nav_command(.4, .2, True)
        raise RuntimeError("operation failed after state change")
    monkeypatch.setattr(node, "_start_task", broken)
    response = node.submit_task(command())
    assert response["ok"] is False
    assert node.transport.candidate["linear_m_s"] == 0.
    assert node.ledger.task("task-one")["state"] == "failed"


def test_empty_transport_status_is_valid_json(tmp_path):
    node = OnboardNode(config(), tmp_path / "tasks.json")
    transport = ShadowRosTransport({}, node._callbacks)
    assert json.dumps(transport.status(), allow_nan=False)


def test_goto_arrival_does_not_establish_race_stage_completion(tmp_path):
    node = prepared_node(tmp_path)
    assert node.submit_task(command())["ok"]
    node.transport._data["localization"]["x"] = 1.
    node.tick()
    assert node.ledger.task("task-one")["state"] == "succeeded"
    observer = node.task_snapshot()["stage_observer"]
    assert observer["stage_passed"] is False
    assert observer["motion_gate_validated"] is False
    assert observer["state"] != "complete"


def test_closed_map_revisions_keep_frontier_task_waiting(tmp_path, monkeypatch):
    from lite2_sim.onboard.runtime_node import load_onboard_config

    config_path = tmp_path / "host-config.json"
    config_path.write_text(json.dumps({"explore": {"exploration_controller": "legacy",
                                                  "shared_core_enabled": True}}), encoding="utf-8")
    settings = load_onboard_config(config_path)
    node = prepared_node(tmp_path, settings)
    grid = node.map
    for x in range(grid.width):
        grid.set(x, 0, 100)
        grid.set(x, grid.height - 1, 100)
    for y in range(grid.height):
        grid.set(0, y, 100)
        grid.set(grid.width - 1, y, 100)
    grid.source_stamp = 100.
    assert node.submit_task(command("START"))["ok"]
    origin = time.monotonic()
    for elapsed, revision in ((.05, 100.), (4., 100.), (5., 101.), (6., 102.)):
        grid.source_stamp = revision
        now = origin + elapsed
        with monkeypatch.context() as clock:
            clock.setattr(time, "monotonic", lambda: now)
            refresh(node, now)
            node.tick(now)
        if revision < 102.:
            assert node.ledger.task("task-one")["state"] == "running"
    assert node.exploration_state.get("shared_core", {}).get("status") == "map_complete", node.exploration_state
    assert node.rescue_mission.state == "perceiving"
    assert node.ledger.task("task-one")["state"] == "running"
    assert node.transport.candidate["linear_m_s"] == node.transport.candidate["angular_rad_s"] == 0.


def test_explores_until_region_is_reachable_then_stops_only_with_valid_pose(tmp_path, monkeypatch):
    node = prepared_node(tmp_path, Config({"explore": {"shared_core_enabled": True,
                                                       "finish_region_min_goals": 0}}))
    grid = node.map
    for y in range(grid.height):
        for x in range(48, grid.width):
            grid.set(x, y, -1)
    try:
        now = time.monotonic()
        refresh(node, now)
        result = node.submit_task(command("START", finish_region={"x": 2.1, "y": 0.}))
        assert result["ok"]
        node.tick(now)
        assert node.nav.snapshot().goal[:2] != [2.1, 0.]
        for y in range(grid.height):
            for x in range(48, grid.width):
                grid.set(x, y, 0)
        node.nav.cancel("fixture frontier finished")
        now += 4.
        monkeypatch.setattr(time, "monotonic", lambda: now)
        refresh(node, now)
        node.tick(now)
        assert node.nav.snapshot().goal[:2] == [2.1, 0.]
        assert node.ledger.task("task-one")["state"] == "running"

        now += .1
        refresh(node, now)
        node.transport._data["localization"].update(x=1.7, y=0., valid=False)
        node.tick(now)
        assert node.ledger.task("task-one")["state"] == "running"
        now += .1
        refresh(node, now)
        node.transport._data["localization"].update(x=1.7, y=0.)
        node.tick(now)
        assert node.rescue_mission.state == "completed"
        assert node.ledger.task("task-one")["result"] == "finish_region_reached"
        assert node.ledger.task("task-one")["state"] == "succeeded"
        assert node.transport.candidate["linear_m_s"] == node.transport.candidate["angular_rad_s"] == 0.
    finally:
        node.shutdown()


def test_finish_region_completes_only_after_min_goals(tmp_path):
    """不同 H：finish_region 覆盖起点时，未完成 min_goals 个探索目标前不完成。"""
    node = prepared_node(tmp_path, Config({"explore": {"shared_core_enabled": True}}))
    try:
        now = time.monotonic()
        refresh(node, now)
        assert node.submit_task(command("START", task_id="finish-task",
                                        command_id="finish-start",
                                        finish_region={"x": 0.2, "y": 0.}))["ok"]
        node.tick(now)
        assert node.ledger.task("finish-task")["state"] == "running"
        assert node.exploration_state["state"] != "completed"
        assert any(event["code"] == "finish_region_not_armed"
                   for event in node.events.recent(10))
        node.exploration_state["goals_visited"] = 1
        node.tick(now + .1)
        assert node.rescue_mission.state == "completed"
        assert node.ledger.task("finish-task")["result"] == "finish_region_reached"
        assert node.ledger.task("finish-task")["state"] == "succeeded"
    finally:
        node.shutdown()


def test_blocked_goto_has_final_failure_result(tmp_path):
    node = prepared_node(tmp_path)
    assert node.submit_task(command())["ok"]
    node.nav.finish("blocked", "path obstacle")
    node.tick()
    assert node.ledger.task("task-one")["state"] == "failed"
    assert node.ledger.task("task-one")["result"] == "blocked"

def test_autonomous_start_escape_is_bounded_and_safety_gated(tmp_path, monkeypatch):
    settings = Config({"map": {"demo": False},
                       "explore": {"exploration_controller": "legacy",
                                   "shared_core_enabled": True,
                                   "start_escape_autonomy": True}})
    node = prepared_node(tmp_path, settings)
    try:
        assert node.submit_task(command("START"))["ok"]
        node.motion_output_enabled = True
        node.external_source = FakeSource()
        now = time.monotonic()
        node.operator_id = 1
        node.last_operator_activity = now
        calls = node.external_source.goals
        node._maybe_start_escape(now, (0., 0., 0.),
                                 dict(x=1.2, y=0.4, distance_m=0.6, relative_deg=12.0))
        assert calls == [(1.2, 0.4, pytest.approx(math.atan2(0.4, 1.2)))]
        assert node._start_escape is not None
        assert any(event["code"] == "start_escape_begin"
                   for event in node.events.recent(20))
        node.nav._state = "arrived"
        node._tick_start_escape(now + .5, (0., 0., 0.))
        assert node._start_escape is None
        assert node._start_escape_attempts == 1
        node.safety.engage_estop("test")
        node._maybe_start_escape(now + 1., (0., 0., 0.),
                                 dict(x=1.2, y=0.4, distance_m=0.6))
        assert calls == [(1.2, 0.4, pytest.approx(math.atan2(0.4, 1.2)))]
    finally:
        node.shutdown()


def test_start_escape_gives_up_after_three_attempts(tmp_path, monkeypatch):
    settings = Config({"map": {"demo": False},
                       "explore": {"exploration_controller": "legacy",
                                   "shared_core_enabled": True,
                                   "start_escape_autonomy": True}})
    node = prepared_node(tmp_path, settings)
    try:
        assert node.submit_task(command("START"))["ok"]
        node.motion_output_enabled = True
        node.external_source = FakeSource()
        now = time.monotonic()
        node.operator_id = 1
        node.last_operator_activity = now
        calls = []
        monkeypatch.setattr(node.nav, "set_escape_goal",
                            lambda x, y, grid, pose, now: calls.append((x, y)) or (True, "ok"))
        node._start_escape_attempts = 3
        node._maybe_start_escape(now, (0., 0., 0.),
                                 dict(x=1.2, y=0.4, distance_m=0.6))
        assert calls == []
        assert any(event["code"] == "start_escape_giveup"
                   for event in node.events.recent(20))
    finally:
        node.shutdown()

def test_onboard_snapshot_reports_system_managed_mapping(tmp_path):
    node = prepared_node(tmp_path)
    try:
        mapping = node.snapshot()["mapping"]
        assert mapping["mode"] == "system_managed"
        assert mapping["map_loaded"] is True
        assert mapping["auto_state"] == "updating"
        node.transport._data["map"]["received_monotonic_s"] = time.monotonic() - 20.
        mapping = node.snapshot()["mapping"]
        assert mapping["auto_state"] == "stale"
        node.map = None
        mapping = node.snapshot()["mapping"]
        assert mapping["auto_state"] == "waiting_for_first_map"
        assert mapping["map_loaded"] is False
    finally:
        node.shutdown()

def test_manual_disarm_sets_the_latch(tmp_path, monkeypatch):
    node, transport, calls, clock = live_node(tmp_path, monkeypatch)
    try:
        assert node.submit_task(command("START"))["ok"]
        assert node.disarm()[0]
        assert node._manual_disarm is True
        assert not transport.owns_control()
    finally:
        node.shutdown()


def test_unintended_lease_loss_is_rearmed(tmp_path, monkeypatch):
    node, transport, calls, clock = live_node(tmp_path, monkeypatch)
    try:
        assert node.submit_task(command("START"))["ok"]
        transport._token = None
        attempts = []
        monkeypatch.setattr(node, "arm", lambda automatic=False:
                            attempts.append(automatic) or (True, "已恢复"))
        node._restore_execution_lease(clock["now"])
        deadline = time.time() + 2.0
        while not attempts and time.time() < deadline:
            time.sleep(.01)
        assert attempts == [True]
    finally:
        node.shutdown()


def test_manual_disarm_latches_automatic_rearm_off(tmp_path, monkeypatch):
    node, transport, calls, clock = live_node(tmp_path, monkeypatch)
    try:
        assert node.submit_task(command("START"))["ok"]
        node.disarm()
        transport._token = None
        attempts = []
        monkeypatch.setattr(node, "arm", lambda automatic=False:
                            attempts.append(automatic) or (True, "已恢复"))
        node._restore_execution_lease(clock["now"])
        time.sleep(.1)
        assert attempts == []
    finally:
        node.shutdown()


def test_estop_latches_automatic_rearm_off(tmp_path, monkeypatch):
    node, transport, calls, clock = live_node(tmp_path, monkeypatch)
    try:
        assert node.submit_task(command("START"))["ok"]
        node.safety.engage_estop("test")
        clock["now"] += .04
        node.tick(clock["now"])
        assert node._manual_disarm is True
        transport._token = None
        attempts = []
        monkeypatch.setattr(node, "arm", lambda automatic=False: attempts.append(automatic))
        node._restore_execution_lease(clock["now"] + .1)
        time.sleep(.1)
        assert attempts == []
    finally:
        node.shutdown()


@pytest.mark.parametrize(("controller", "shared"), [
    ("legacy", False), ("legacy", True), ("sim_ported", False)])
def test_spawned_planner_routes_each_onboard_controller(tmp_path, controller, shared):
    from lite2_sim.onboard.runtime import EXPLORATION_PLAN_PENDING

    settings = Config({"explore": {"exploration_controller": controller,
                                  "shared_core_enabled": shared}})
    node = prepared_node(tmp_path, settings)
    try:
        grid = node.map
        for y in range(grid.height):
            for x in range(48, grid.width):
                grid.set(x, y, -1)
        assert node.submit_task(command("START"))["ok"]
        pose = (0., 0., 0.)
        now = time.monotonic()
        assert node._exploration_plan(grid, pose, now, shared) is EXPLORATION_PLAN_PENDING
        # The production child imports and unpickles the actual planner.
        node._pending_plan[0].result(timeout=15)
        decision = node._exploration_plan(grid, pose, now + 0.1, shared)
        target = decision.get("goal") if shared else decision
        assert target is not None
        assert node._submit_exploration_goal(target, pose)[0]
        assert node.nav.state == "following"
    finally:
        node.shutdown()


def test_pending_exploration_keeps_zero_and_cancel_drops_stale_plan(tmp_path, monkeypatch):
    class DeferredExecutor:
        def __init__(self, **kwargs):
            self.future = Future()

        def submit(self, work, *args):
            self.work = work
            self.args = args
            return self.future

        def shutdown(self, **kwargs):
            pass

    monkeypatch.setattr("lite2_sim.onboard.runtime.ProcessPoolExecutor", DeferredExecutor)
    node, transport, calls, clock = live_node(tmp_path, monkeypatch)
    try:
        assert node.submit_task(command("START"))["ok"]
        for _ in range(4):
            clock["now"] += 0.04
            node.tick()
        pool = node._planner_pool
        assert not pool.future.done()
        assert node.nav.state == "idle"
        assert not any(data.get("linear_m_s") or data.get("angular_rad_s")
                       for action, data in calls if action == "velocity")
        assert node.submit_task(command("CANCEL", command_id="cancel"))["ok"]
        pool.future.set_result(pool.work(*pool.args))
        node.tick()
        assert node.ledger.task("task-one")["state"] == "cancelled"
        assert node.nav.state not in ("following", "aligning")
    finally:
        node.shutdown()


def test_transport_measures_freshness_after_taking_snapshot_lock(monkeypatch):
    from types import SimpleNamespace

    transport = ShadowRosTransport({}, SimpleNamespace())
    clock = {"now": 9.99}

    class UpdateBeforeLock:
        def __enter__(self):
            clock["now"] = 10.01
            transport._data["sensors"] = {
                "lidar": {"received_monotonic_s": 10., "age_s": .02, "valid": True}
            }

        def __exit__(self, *exc):
            return False

    monkeypatch.setattr(time, "monotonic", lambda: clock["now"])
    transport._lock = UpdateBeforeLock()
    lidar = transport.status()["sensors"]["lidar"]
    assert lidar["valid"] is True
    assert lidar["age_s"] == pytest.approx(.03)


@pytest.mark.parametrize(("controller", "shared"), [
    ("legacy", False), ("legacy", True), ("sim_ported", False)])
def test_first_blocked_frontier_replans_same_goal_without_suppressing(
        tmp_path, monkeypatch, controller, shared):
    settings = Config({"explore": {"exploration_controller": controller,
                                  "shared_core_enabled": shared}})
    node, transport, _, clock = live_node(tmp_path, monkeypatch, settings)
    try:
        assert node.submit_task(command("START"))["ok"]
        clock["now"] += .04
        node.tick()
        goal = node._exploration_goal
        assert goal is not None
        node.nav.finish("blocked", "new map temporarily obstructed the path")
        clock["now"] += 1.1
        refresh(node)
        transport._data["execution"]["command_source"] = "onboard_local"
        node.tick()
        assert node._exploration_goal == goal
        assert node.nav.state == "following"
        assert not node.explorer.stats().get("blacklisted")
    finally:
        node.shutdown()



def test_exploration_probe_uses_clear_ground_and_stops_on_map_change(tmp_path, monkeypatch):
    node = OnboardNode(config(), tmp_path / "probe-tasks.json", control_socket="/fake/control.sock")
    node.external_source = FakeSource()
    node.transport = OnboardExecutionTransport({"limits": node.config.get("limits")},
                                               node._callbacks, node.control_socket)
    monkeypatch.setattr(node.transport, "owns_control", lambda: True)
    monkeypatch.setattr(node.transport, "_request", lambda *args, **kwargs: {"ok": True})
    now = 100.0
    monkeypatch.setattr(time, "monotonic", lambda: now)
    pose = (0., 0., 0.)
    try:
        node.load_map(GridMap(60, 40, .1, (-3., -2., 0.), data=bytes(2400), name="map"))
        node.ledger.put_task("explore", "START", {}, "running")
        node.operator_id = 1
        node.last_operator_activity = now
        assert node._can_execute_navigation()
        assert node._start_exploration_probe(now, pose)
        assert node.nav.snapshot().goal[:2] == [.55, 0.]
        assert node._tick_exploration_probe(now + .1, pose, can_plan=True)
        node.external_source.command = {"linear": .4, "angular": .5}
        # 第三批：探针不再叠加第二套限幅，TEB 建议原样进入安全链。
        assert node._apply_navigation_suggestion(None) == [.4, .5]

        # The next probe heads back from the reached position, but only with an
        # active rear guard. TEB keeps ownership of the velocity decision.
        node.nav.finish("arrived", "probe reached")
        pose = (.55, 0., 0.)
        assert not node._tick_exploration_probe(now + .2, pose, can_plan=True)
        monkeypatch.setattr(node.transport, "status", lambda: {
            "execution": {"obstacle_guard": {"mode": "motion_guard",
                                              "reverse_guard_enabled": True,
                                              "source_missing": False}},
        })
        assert node._start_exploration_probe(now + 1.1, pose)
        assert node.external_source.goals[-1] == (0., 0., 0.)
        assert node._apply_navigation_suggestion(None) == [.4, .5]
        node.external_source.command = {"linear": -.4, "angular": -.5}
        assert node._apply_navigation_suggestion(None) == [-.4, -.5]
        assert node._tick_exploration_probe(now + 1.2, pose, can_plan=True)

        node.map = GridMap(60, 40, .1, (-3., -2., 0.), data=bytes([100]) * 2400, name="map")
        assert not node._tick_exploration_probe(now + 1.3, pose, can_plan=True)
        assert node._exploration_probe is None
        assert node.nav.state == "cancelled"
        assert not node._start_exploration_probe(now + 2, pose)
    finally:
        node.shutdown()


@pytest.mark.parametrize("obstacle_x,expected", [(None, .55), (.82, .40), (.65, -.55)])
def test_no_frontier_probe_in_narrow_known_corridor(tmp_path, monkeypatch, obstacle_x, expected):
    node = OnboardNode(config(), tmp_path / "probe.json", control_socket="/fake/control.sock")
    try:
        node.external_source = FakeSource()
        node.transport = OnboardExecutionTransport({"limits": node.config.get("limits")},
                                                   node._callbacks, node.control_socket)
        monkeypatch.setattr(node.transport, "owns_control", lambda: True)
        monkeypatch.setattr(node, "_can_execute_navigation", lambda: True)
        monkeypatch.setattr(node, "_reverse_guard_available", lambda: False)
        pose = (0., 0., 0.)
        monkeypatch.setattr(node, "map_pose", lambda: pose)
        grid = GridMap(100, 100, .05, (-2.5, -2.5, 0.), data=bytes(10000))
        if obstacle_x is None:
            # A wall inside the global inflation radius but outside the body.
            for x in range(grid.width):
                grid.set(x, grid.world_to_index(0., .32)[1], 100)
        else:
            grid.set(*grid.world_to_index(obstacle_x, 0.), -1)
        node.load_map(grid)
        now = time.monotonic()
        assert node._start_exploration_probe(now, pose)
        assert node.nav.snapshot().goal[0] == pytest.approx(expected)
        if expected < 0:
            # Without reverse protection the first TEB goal only turns in place.
            x, y, yaw = node.external_source.goals[-1]
            assert (x, y) == pose[:2]
            assert abs(yaw) == pytest.approx(math.pi)
            assert node._tick_exploration_probe(now + .1, (0., 0., 90.), True)
            grid.set(*grid.world_to_index(0., .32), 100)
            assert not node._tick_exploration_probe(now + .2, (0., 0., 90.), True)
    finally:
        node.shutdown()


def test_teb_completing_note_once_per_goal_and_reset_by_cancel(tmp_path):
    """完成宽限事件每目标只记一次；取消目标时清除完成状态。"""
    node = prepared_node(tmp_path)
    try:
        node.external_source = FakeSource()
        node._planner_goal_id = "goal-1"
        node._note_teb_completing("goal-1", state="STATUS_ACTIVE",
                                  cmd_frames=2, cmd_vel_age_s=0.2)
        node._note_teb_completing("goal-1", state="STATUS_ACTIVE",
                                  cmd_frames=3, cmd_vel_age_s=0.3)
        events = [event for event in node.events.recent(50)
                  if event["code"] == "teb_stop_settle"]
        assert len(events) == 1
        assert events[0]["detail"]["cmd_frames"] == 2
        assert events[0]["detail"]["cmd_vel_age_s"] == 0.2
        assert node._teb_completing_goal_id == "goal-1"
        node._cancel_external_goal()
        assert node._teb_completing_goal_id is None
    finally:
        node.shutdown()
