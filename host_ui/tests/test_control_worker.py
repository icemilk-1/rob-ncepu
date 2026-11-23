"""Slow exploration work must leave the web event loop available."""
import threading
import time

from fastapi.testclient import TestClient

from host_ui.app import server
from host_ui.app.config import Config
from host_ui.app.node import HostNode
from host_ui.app.types import Frame, GridMap
from host_ui.tests.test_node import FakeTransport


def prepared_node():
    config = Config({"record": {"enabled": False}, "map": {"demo": False},
                     "safety": {"require_operator": False},
                     "explore": {"shared_core_enabled": False}})
    node = HostNode(config)
    transport = FakeTransport()
    transport.armed = True
    node.transport = transport
    node.map = GridMap(60, 60, 0.05, data=bytes(60 * 60))
    node._on_frame(Frame("fake", time.monotonic(), (1.5, 1.5, 0), (0, 0, 0), basic=6))
    assert node.start_exploration()[0]
    return node, transport


def test_slow_frontier_selection_keeps_status_and_estop_available(monkeypatch):
    node, transport = prepared_node()
    entered = threading.Event()
    release = threading.Event()
    active = 0
    maximum_active = 0

    def slow_goal(grid, pose, now):
        nonlocal active, maximum_active
        active += 1
        maximum_active = max(maximum_active, active)
        entered.set()
        release.wait(2)
        active -= 1
        return None

    monkeypatch.setattr(node.explorer, "next_goal", slow_goal)
    monkeypatch.setattr(server, "HostNode", lambda config: node)
    try:
        with TestClient(server.create_app(node.config, auto_connect=False)) as client:
            assert entered.wait(1)
            started = time.monotonic()
            status = client.get("/api/status")
            assert status.status_code == 200
            assert time.monotonic() - started < 0.4
            started = time.monotonic()
            result = client.post("/api/estop", json={"engaged": True})
            assert result.json()["ok"]
            assert time.monotonic() - started < 0.4
            assert node.safety.estop
            assert transport.estop_calls == 1
            assert active == 1
            release.set()
    finally:
        release.set()
    assert maximum_active == 1
    assert transport.last_command == (0.0, 0.0)


def test_finishing_tick_cannot_send_after_shutdown(monkeypatch):
    node, transport = prepared_node()
    entered = threading.Event()
    release = threading.Event()
    calls = []

    def slow_goal(grid, pose, now):
        entered.set()
        release.wait(2)
        return None

    monkeypatch.setattr(node.explorer, "next_goal", slow_goal)
    monkeypatch.setattr(transport, "send_velocity", lambda v, w: calls.append((v, w)))
    worker = threading.Thread(target=node.tick, daemon=True)
    worker.start()
    try:
        assert entered.wait(1)
        node.shutdown()
        calls_at_shutdown = list(calls)
    finally:
        release.set()
        worker.join(2)
    assert not worker.is_alive()
    assert calls == calls_at_shutdown


def test_navigation_snapshot_lock_wait_stays_off_web_event_loop(monkeypatch):
    node, _ = prepared_node()
    node.stop_exploration()
    locked = threading.Event()
    release = threading.Event()
    snapshot_started = threading.Event()
    original_snapshot = node.snapshot

    def hold_navigation_lock():
        with node.nav._lock:
            locked.set()
            release.wait(2)

    def snapshot():
        snapshot_started.set()
        return original_snapshot()

    monkeypatch.setattr(node, "snapshot", snapshot)
    monkeypatch.setattr(server, "HostNode", lambda config: node)
    holder = threading.Thread(target=hold_navigation_lock, daemon=True)
    holder.start()
    try:
        assert locked.wait(1)
        with TestClient(server.create_app(node.config, auto_connect=False)) as client:
            assert snapshot_started.wait(1)
            started = time.monotonic()
            assert client.get("/api/kinds").status_code == 200
            assert time.monotonic() - started < 0.4
            assert not release.is_set()
            release.set()
    finally:
        release.set()
        holder.join(2)
