"""地图定位接入、定位失效停车及探索失败预算的离线集成回归。"""
import threading
import time

import pytest

import host_ui.app.node as node_module
from host_ui.app.config import Config
from host_ui.app.mapstore import load_map_file
from host_ui.app.node import HostNode
from host_ui.app.transports.ssh_ros import SshRosTransport


@pytest.fixture
def navigation_clock(monkeypatch):
    """Advance elapsed time without sleeps while preserving normal thread waits."""
    real_monotonic = time.monotonic
    offset = [0.0]
    monkeypatch.setattr(time, "monotonic", lambda: real_monotonic() + offset[0])

    def advance(seconds):
        offset[0] += seconds

    return advance


def refresh_robot(transport):
    """State, odometry and execution can remain alive independently of octomap."""
    transport._receive({"type": "localization", "data": {
        "x": 0.0, "y": 0.0, "yaw_deg": 0.0, "age_s": 0.01,
        "frame": "map", "source": "hdl_graph_slam", "valid": True,
    }})
    transport._receive({"type": "state", "data": {
        "position": [1.0, 2.0, 0.3], "rpy_deg": [0.0, 0.0, 45.0], "basic": 6,
    }})
    transport._receive({"type": "execution", "data": {
        "reason": "enabled", "control": {"armed": True, "mode_confirmed": True},
    }})


def test_posture_releases_posture_lock_before_stop_all(localized_node, monkeypatch):
    """与 set_mapping 同形的锁序约束：stop_all 不得在 _posture_lock 内调用。"""
    node, transport = localized_node
    observed = {"lock_free": False}

    def fake_stop_all(*args, **kwargs):
        def probe():
            with node._posture_lock:
                observed["lock_free"] = True
        thread = threading.Thread(target=probe, daemon=True)
        thread.start()
        thread.join(timeout=0.5)
        return True, "test stop"

    monkeypatch.setattr(node, "stop_all", fake_stop_all)
    monkeypatch.setattr(transport, "set_posture",
                        lambda action, cancel=None, timeout_s=None: (True, "ok"))
    ok, message = node.posture("lie")
    assert ok, message
    assert observed["lock_free"], "posture held _posture_lock while calling stop_all"
    if node._posture_thread is not None:
        node._posture_thread.join(timeout=2.0)


def test_set_mapping_releases_node_lock_before_stop_all(localized_node, monkeypatch):
    """ABBA 死锁回归：tick 的锁序是 _mission_lock → _lock，set_mapping 不得在
    持有 _lock 时调用 stop_all（OnboardNode.stop_all 会取 _mission_lock）。"""
    node, _transport = localized_node
    observed = {"lock_free": False}

    def fake_stop_all(*args, **kwargs):
        def probe():
            with node._lock:
                observed["lock_free"] = True
        thread = threading.Thread(target=probe, daemon=True)
        thread.start()
        thread.join(timeout=0.5)
        return True, "test stop"

    monkeypatch.setattr(node, "stop_all", fake_stop_all)
    ok, message = node.set_mapping(False)
    assert ok, message
    assert observed["lock_free"], "set_mapping held self._lock while calling stop_all"
    thread = node._mapping_thread
    if thread is not None:
        thread.join(timeout=2.0)


@pytest.fixture
def localized_node(navigation_clock):
    node = HostNode(Config({
        "link": {"kind": "ssh_ros"},
        "map": {"demo": False},
        "explore": {"shared_core_enabled": False},
        "safety": {"require_operator": False},
    }))
    transport = SshRosTransport({}, node._callbacks)
    node.transport = transport
    # 只注入实际消息解析入口，整个测试不启动 SSH 或 IO 线程。
    transport._started = True
    transport._link_ok = True
    transport._receive({"type": "map", "data": {
        "width": 60, "height": 60, "resolution": 0.1,
        "origin": [-3.0, -3.0, 0.0], "data": [0] * 3600, "name": "map",
        "stamp": 1234.0, "age_s": 0.0,
    }})
    refresh_robot(transport)
    return node, transport


def test_map_pose_uses_map_localization_instead_of_vendor_odometry(localized_node):
    node, _ = localized_node
    assert node.frame.position[:2] == (1.0, 2.0)
    assert node.map_pose() == (0.0, 0.0, 0.0)
    assert node.snapshot()["map_pose"] == {"x": 0.0, "y": 0.0, "yaw_deg": 0.0}


def test_localization_expiry_cancels_active_navigation_with_zero(localized_node):
    node, transport = localized_node
    assert node.set_goal(1.0, 0.0)[0]
    node.tick()
    assert transport.command[0] > 0.0
    with transport.lock:
        transport.localization["received"] = (
            time.monotonic() - transport.state_timeout_s - 0.1)
    assert transport.status()["connected"] is True
    assert transport.status()["localization"]["valid"] is False
    assert node.map_pose() is None
    node.tick()
    assert node.nav.state == "cancelled"
    assert "定位" in node.nav.snapshot().message
    assert transport.command[:2] == (0.0, 0.0)
    assert node.safety.snapshot()["nav_active"] is False


def test_localization_requires_connected_link_and_matching_map_frame(localized_node):
    node, transport = localized_node
    transport._link_ok = False
    assert node.map_pose() is None
    transport._link_ok = True
    transport.localization["frame"] = "another_map"
    assert node.map_pose() is None
    assert not node.set_goal(1.0, 0.0)[0]
    transport.localization["frame"] = "/map"
    assert node.map_pose() == (0.0, 0.0, 0.0)


@pytest.mark.parametrize("field,value", [
    ("x", float("nan")), ("y", float("inf")), ("yaw_deg", "bad"),
    ("age_s", -0.1), ("age_s", None),
])
def test_invalid_localization_is_rejected_without_breaking_status(localized_node, field, value):
    node, transport = localized_node
    payload = {"x": 0.0, "y": 0.0, "yaw_deg": 0.0, "age_s": 0.0,
               "frame": "map", "valid": True}
    payload[field] = value
    transport._receive({"type": "localization", "data": payload})
    assert transport.status()["localization"]["valid"] is False
    assert node.map_pose() is None


def test_save_map_roundtrip_preserves_cells_and_uses_unique_paths(localized_node, monkeypatch, tmp_path):
    node, _ = localized_node
    monkeypatch.setattr(node_module, "REPO_ROOT", tmp_path)
    node.map.set(12, 23, 100)
    node.map.set(22, 11, -1)
    ok, first = node.save_map()
    assert ok
    ok, second = node.save_map()
    assert ok and first != second
    restored = load_map_file(first)
    assert restored.data == node.map.data
    assert restored.origin == node.map.origin
    assert restored.resolution == node.map.resolution


def test_mapping_request_returns_while_transport_waits(localized_node):
    node, transport = localized_node
    entered = threading.Event()
    release = threading.Event()

    def wait_for_transport(running):
        assert running is True
        entered.set()
        assert release.wait(2.0)
        return True, "mapping started"

    transport.set_mapping = wait_for_transport
    try:
        assert node.set_mapping(True)[0]
        assert entered.wait(1.0)
        assert node._mapping_request["state"] == "starting"
        assert not node.set_mapping(True)[0]
    finally:
        release.set()
        if node._mapping_thread is not None:
            node._mapping_thread.join(2.0)
    assert node._mapping_request == {}


def test_exploration_cools_down_after_consecutive_motion_failures(
        localized_node, monkeypatch, navigation_clock):
    node, transport = localized_node
    targets = iter([(0.5, 0.0), (1.0, 0.0), (1.5, 0.0)])
    monkeypatch.setattr(node.explorer, "next_goal", lambda *args: next(targets))
    assert node.start_exploration()[0]
    node.tick()
    for failure in range(1, 4):
        node.nav.finish("stuck", "no motion progress")
        navigation_clock(1.1)
        refresh_robot(transport)
        node.tick()
        assert node.exploration_state["consecutive_failures"] == (
            failure if failure < 3 else 0)
    assert node.exploration_state["state"] == "active"
    assert node.exploration_state["consecutive_failures"] == 0
    assert node.exploration_state["blacklisted"] == 3


def test_arrival_resets_exploration_failure_budget(
        localized_node, monkeypatch, navigation_clock):
    node, transport = localized_node
    targets = iter([(0.5, 0.0), (1.0, 0.0), (1.5, 0.0)])
    monkeypatch.setattr(node.explorer, "next_goal", lambda *args: next(targets))
    assert node.start_exploration()[0]
    node.tick()
    node.nav.finish("blocked", "blocked route")
    navigation_clock(1.1)
    refresh_robot(transport)
    node.tick()
    assert node.exploration_state["consecutive_failures"] == 1
    node.nav.finish("arrived", "reached next goal")
    node.tick()
    assert node.exploration_state["consecutive_failures"] == 0
    assert node.exploration_state["goals_visited"] == 1


def test_exploration_failure_event_carries_goal_diagnosis(
        localized_node, monkeypatch, navigation_clock):
    """探索目标失败事件携带只读诊断：目标膨胀原因 + inflate/未知区/地图版本。"""
    node, transport = localized_node
    targets = iter([(0.5, 0.0), (1.0, 0.0), (1.5, 0.0)])
    monkeypatch.setattr(node.explorer, "next_goal", lambda *args: next(targets))
    assert node.start_exploration()[0]
    node.tick()
    diagnosis = {"role": "goal", "status": "goal_blocked",
                 "inflation_radius_m": 0.45,
                 "inflation_sources": {"occupied": {"cell": [5, 5]}},
                 "map_data_sha256": "abc123", "map_identity": "map"}
    node.nav.last_goal_diagnosis = dict(diagnosis)
    node.nav.finish("blocked", "blocked route")
    navigation_clock(1.1)
    refresh_robot(transport)
    node.tick()
    failures = [event for event in node.events.recent(30)
                if event["code"] == "exploration_goal"
                and event["message"].startswith("探索目标失败")]
    assert failures
    detail = failures[-1]["detail"]
    assert detail["goal_diagnosis"] == diagnosis
    assert detail["inflate_m"] == node.config.get("nav.inflate_m") == 0.45
    assert detail["allow_unknown"] is False
    assert detail["map_revision"] == node.map_revision


def test_map_expiry_cancels_navigation_even_with_fresh_odometry(
        localized_node, navigation_clock):
    node, transport = localized_node
    assert node.set_goal(1.0, 0.0)[0]
    node.tick()
    assert transport.command[0] > 0
    navigation_clock(8.1)
    refresh_robot(transport)
    status = transport.status()
    assert status["connected"] and status["localization"]["valid"]
    assert not status["map_health"]["valid"]
    assert node.map_pose() is not None
    node.tick()
    assert node.nav.state == "cancelled"
    assert "地图过期" in node.nav.snapshot().message
    assert transport.command[:2] == (0.0, 0.0)
    assert not node.safety.snapshot()["nav_active"]
    assert not node.set_goal(1.0, 0.0)[0]


def test_exploration_requires_fresh_map_even_with_valid_localization(
        localized_node, navigation_clock):
    node, transport = localized_node
    navigation_clock(8.1)
    refresh_robot(transport)
    ok, message = node.start_exploration()
    assert not ok and "地图" in message
    assert node.exploration_state["state"] == "idle"
    assert transport.command[:2] == (0.0, 0.0)


def test_map_expiry_cancels_active_exploration_and_stops_motion(
        localized_node, monkeypatch, navigation_clock):
    node, transport = localized_node
    monkeypatch.setattr(node.explorer, "next_goal", lambda *args: (1.0, 0.0))
    assert node.start_exploration()[0]
    node.tick()
    assert node.exploration_state["state"] == "active"
    assert transport.command[0] > 0
    navigation_clock(8.1)
    refresh_robot(transport)
    node.tick()
    assert node.exploration_state["state"] == "active"
    assert transport.command[:2] == (0.0, 0.0)
    navigation_clock(1.1)
    refresh_robot(transport)
    node.tick()
    assert node.exploration_state["state"] == "cancelled"
    assert "地图过期" in node.exploration_state["message"]
    assert node.nav.state == "cancelled"
    assert transport.command[:2] == (0.0, 0.0)


def test_arrival_waits_for_new_observations_before_selecting_another_goal(
        localized_node, monkeypatch, navigation_clock):
    node, transport = localized_node
    calls = []

    def select_goal(*args):
        calls.append(args)
        return (0.5 + len(calls) * 0.5, 0.0)

    monkeypatch.setattr(node.explorer, "next_goal", select_goal)
    assert node.start_exploration()[0]
    node.tick()
    node.nav.finish("arrived", "observed first frontier")
    node.tick()
    assert len(calls) == 1
    assert node.exploration_state["goals_visited"] == 1
    assert transport.command[:2] == (0.0, 0.0)
    navigation_clock(2.9)
    refresh_robot(transport)
    node.tick()
    assert len(calls) == 1
    assert transport.command[:2] == (0.0, 0.0)
    navigation_clock(0.2)
    refresh_robot(transport)
    node.tick()
    assert len(calls) == 2
