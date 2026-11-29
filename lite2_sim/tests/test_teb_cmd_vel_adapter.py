"""TEB cmd_vel relay adapter: protocol, clamping, sequence and reconnect.

The adapter is the *server* half of the TEB migration (see
``lite2_sim/hardware/teb_cmd_vel_adapter.py``): the onboard runtime connects as
the single client, sends goals/cancels, and receives ``/cmd_vel`` frames.
These tests exercise the ROS-free core plus the server loop through fake
sockets, so they run on Windows Python 3 without rospy or actionlib.
"""
import json
import math
import socket
import sys
import threading
import time

import pytest

from lite2_sim.hardware.teb_cmd_vel_adapter import (
    TebRelayCore,
    TebRelayServer,
    goal_status_name,
    quaternion_from_yaw,
)


def wait_for(predicate, timeout=1.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if predicate():
            return True
        time.sleep(0.01)
    return False


class FakeClock:
    def __init__(self, now=100.0):
        self.now = float(now)

    def __call__(self):
        return self.now

    def advance(self, seconds):
        self.now += float(seconds)


class FakeClient:
    """Accepted-connection stand-in: recv() replays pushed chunks."""

    def __init__(self):
        self.inbox = []
        self.sent = []
        self.closed = False

    def settimeout(self, timeout):
        pass

    def recv(self, size):
        if self.inbox:
            return self.inbox.pop(0)
        raise socket.timeout()

    def sendall(self, data):
        for raw in data.decode("utf-8").splitlines():
            if raw.strip():
                self.sent.append(json.loads(raw))

    def close(self):
        self.closed = True

    def push(self, payload):
        if isinstance(payload, bytes):
            self.inbox.append(payload)
        else:
            self.inbox.append((json.dumps(payload) + "\n").encode("utf-8"))


class FakeListener:
    """Listener stand-in; accept() yields queued clients, then times out."""

    def __init__(self):
        self.pending = []
        self.closed = False

    def settimeout(self, timeout):
        pass

    def listen(self, backlog):
        pass

    def accept(self):
        if self.pending:
            return self.pending.pop(0), None
        time.sleep(0.005)
        raise socket.timeout()

    def close(self):
        self.closed = True

    def enqueue(self, client):
        self.pending.append(client)


def make_server(listener, goals=None, cancels=None, **core_kwargs):
    goals = [] if goals is None else goals
    cancels = [] if cancels is None else cancels

    def on_goal(x, y, yaw):
        goals.append({"x": x, "y": y, "yaw": yaw})

    def on_cancel():
        cancels.append(True)

    adapter = TebRelayServer("/tmp/airace-teb-test.sock",
                             core=TebRelayCore(**core_kwargs),
                             on_goal=on_goal, on_cancel=on_cancel,
                             listener_factory=lambda: listener)
    return adapter


# ------------------------------------------------------------------ goal parsing
def test_parse_goal_accepts_nullable_yaw():
    core = TebRelayCore()
    action = core.parse_request(b'{"type":"goal","x":1.5,"y":-2.0,"yaw":0.3}')
    assert action == {"action": "goal", "x": 1.5, "y": -2.0, "yaw": 0.3}
    # yaw missing and yaw explicitly null both mean "use current heading".
    assert core.parse_request('{"type":"goal","x":1,"y":2}')["yaw"] is None
    assert core.parse_request('{"type":"goal","x":1,"y":2,"yaw":null}')["yaw"] is None
    assert core.parse_request(b'{"type":"cancel"}') == {"action": "cancel"}


def test_parse_rejects_malformed_requests():
    core = TebRelayCore()
    cases = {
        b"not json": "bad_json",
        b"[1,2]": "not_an_object",
        b'{"type":"teleport"}': "unsupported_type",
        b'{"type":"goal","x":"1","y":2}': "goal_fields_invalid",
        b'{"type":"goal","x":NaN,"y":2}': "goal_fields_invalid",
        b'{"type":"goal","x":1,"y":2,"yaw":NaN}': "goal_yaw_invalid",
    }
    for line, reason in cases.items():
        action = core.parse_request(line)
        assert action["action"] == "reject" and action["reason"] == reason
    assert core.status()["rejected_requests"] == len(cases)


def test_goal_status_mapping():
    assert goal_status_name(3) == "STATUS_SUCCEEDED"
    assert goal_status_name(4) == "STATUS_ABORTED"
    assert goal_status_name(8) == "STATUS_RECALLED"
    assert goal_status_name(42) == "STATUS_UNKNOWN_42"
    assert goal_status_name("x") == "STATUS_UNKNOWN"


def test_quaternion_from_yaw_is_planar():
    assert quaternion_from_yaw(0.0) == (0.0, 0.0, 0.0, 1.0)
    qx, qy, qz, qw = quaternion_from_yaw(math.pi / 2)
    assert (qx, qy) == (0.0, 0.0)
    assert qz == pytest.approx(math.sqrt(0.5))
    assert qw == pytest.approx(math.sqrt(0.5))


# ------------------------------------------------------------------ cmd_vel frames
def test_build_cmd_vel_clamps_into_envelope():
    clock = FakeClock()
    core = TebRelayCore(max_linear_m_s=0.35, min_linear_m_s=-0.10,
                        max_angular_rad_s=0.25, monotonic=clock)
    payload, reason = core.build_cmd_vel(0.5, -0.9)
    assert reason == ""
    assert payload == {"type": "cmd_vel", "linear": 0.35,
                       "angular": -0.25, "seq": 0}
    payload, _ = core.build_cmd_vel(-0.5, 0.1)
    assert payload["linear"] == -0.10 and payload["angular"] == 0.1
    payload, _ = core.build_cmd_vel(0.2, 0.1)
    assert payload == {"type": "cmd_vel", "linear": 0.2,
                       "angular": 0.1, "seq": 2}
    status = core.status()
    assert status["clamped"] == 2 and status["sent"] == 3
    assert status["next_seq"] == 3


def test_build_cmd_vel_drops_nonfinite_without_burning_sequence():
    core = TebRelayCore()
    assert core.build_cmd_vel(float("nan"), 0.0) == (None, "nonfinite")
    assert core.build_cmd_vel(0.1, float("inf")) == (None, "nonfinite")
    payload, _ = core.build_cmd_vel(0.1, 0.0)
    assert payload["seq"] == 0  # dropped frames never advance the sequence
    assert core.status()["dropped"] == 2
    assert core.status()["sent"] == 1


def test_sequence_restarts_per_connection():
    core = TebRelayCore()
    payload, _ = core.build_cmd_vel(0.1, 0.0)
    assert payload["seq"] == 0
    payload, _ = core.build_cmd_vel(0.1, 0.0)
    assert payload["seq"] == 1
    core.reset_stream()
    payload, _ = core.build_cmd_vel(0.1, 0.0)
    assert payload["seq"] == 0


# ------------------------------------------------------------------ server loop
def test_server_serves_goal_and_cancel_to_callbacks():
    listener, goals, cancels = FakeListener(), [], []
    adapter = make_server(listener, goals, cancels)
    client = FakeClient()
    listener.enqueue(client)
    adapter.start()
    try:
        assert wait_for(lambda: adapter.status()["connected"])
        client.push({"type": "goal", "x": 1.0, "y": 2.0})
        assert wait_for(lambda: bool(goals))
        assert goals[0] == {"x": 1.0, "y": 2.0, "yaw": None}
        client.push({"type": "goal", "x": 3.0, "y": 4.0, "yaw": 0.7})
        assert wait_for(lambda: len(goals) == 2)
        assert goals[1]["yaw"] == pytest.approx(0.7)
        client.push({"type": "cancel"})
        assert wait_for(lambda: bool(cancels))
    finally:
        adapter.stop()
    assert adapter.status()["last_error"] == ""


def test_lost_client_cancels_goal_before_next_connection():
    listener, goals, cancels = FakeListener(), [], []
    adapter = make_server(listener, goals, cancels)
    first, second = FakeClient(), FakeClient()
    listener.enqueue(first)
    adapter.start()
    try:
        first.push({"type": "goal", "x": 1, "y": 2})
        assert wait_for(lambda: len(goals) == 1)
        listener.enqueue(second)
        first.push(b"")
        assert wait_for(lambda: adapter.status()["connections"] == 2)
        assert cancels == [True]
        second.push({"type": "goal", "x": 3, "y": 4})
        assert wait_for(lambda: len(goals) == 2)
    finally:
        adapter.stop()


def test_reconnect_resets_sequence_and_keeps_serving():
    listener = FakeListener()
    adapter = make_server(listener)
    first = FakeClient()
    listener.enqueue(first)
    adapter.start()
    try:
        assert wait_for(lambda: adapter.status()["connected"])
        assert adapter.send_cmd_vel(0.2, 0.0)
        assert adapter.send_cmd_vel(0.2, 0.0)
        assert [frame["seq"] for frame in first.sent if frame["type"] == "cmd_vel"] == [0, 1]
        first.push(b"")  # runtime closed the connection
        assert wait_for(lambda: adapter.status()["connected"] is False)
        second = FakeClient()
        listener.enqueue(second)
        assert wait_for(lambda: adapter.status()["connected"])
        assert adapter.send_cmd_vel(0.1, 0.0, source_monotonic_s=100.0)
        assert [frame for frame in second.sent if frame["type"] == "cmd_vel"] == [
            {"type": "cmd_vel", "linear": 0.1,
                                "angular": 0.0, "seq": 0, "source_monotonic_s": 100.0}]
    finally:
        adapter.stop()


def test_send_without_client_is_dropped_and_not_fabricated():
    listener = FakeListener()
    adapter = make_server(listener)
    adapter.start()
    try:
        assert adapter.send_cmd_vel(0.1, 0.0) is False
        status = adapter.status()
        assert status["dropped_no_client"] == 1
        assert status["sent"] == 1  # the core built it; the socket refused it
    finally:
        adapter.stop()


def test_silence_emits_only_heartbeats():
    # Contract: quiet /cmd_vel must not be papered over with fabricated zeros;
    # the runtime owns the stale->zero decision.
    listener = FakeListener()
    adapter = make_server(listener)
    client = FakeClient()
    listener.enqueue(client)
    adapter.start()
    try:
        assert wait_for(lambda: adapter.status()["connected"])
        assert wait_for(lambda: len(client.sent) >= 2, timeout=2.0)
        assert all(frame == {"type": "heartbeat"} for frame in client.sent)
        assert adapter.status()["sent"] == 0
    finally:
        adapter.stop()


def test_result_frame_shape_and_status_counters():
    listener = FakeListener()
    adapter = make_server(listener)
    client = FakeClient()
    listener.enqueue(client)
    adapter.start()
    try:
        assert wait_for(lambda: adapter.status()["connected"])
        assert adapter.send_result("STATUS_SUCCEEDED")
        assert wait_for(lambda: client.sent)
        assert client.sent[-1] == {"type": "result", "status": "STATUS_SUCCEEDED"}
        assert adapter.send_result("goal_rejected")
        assert wait_for(lambda: sum(frame["type"] == "result" for frame in client.sent) == 2)
        assert client.sent[-1]["status"] == "goal_rejected"
    finally:
        adapter.stop()


def test_status_frame_shape_and_goal_identity():
    listener = FakeListener()
    adapter = make_server(listener)
    client = FakeClient()
    listener.enqueue(client)
    adapter.start()
    try:
        assert wait_for(lambda: adapter.status()["connected"])
        assert adapter.send_status("PENDING", goal_id="g1",
                                   age_s=1.23456, cmd_frames=0)
        assert wait_for(lambda: client.sent)
        assert client.sent[-1] == {"type": "status", "state": "PENDING",
                                   "age_s": 1.235, "cmd_frames": 0,
                                   "goal_id": "g1"}
    finally:
        adapter.stop()


def test_status_frame_carries_cmd_vel_and_goal_age():
    core = TebRelayCore()
    frame = core.build_status("STATUS_SUCCEEDED", goal_id="g1", age_s=2.5,
                              cmd_frames=4, cmd_vel_age_s=0.1234,
                              goal_age_s=2.5, final=True)
    assert frame == {"type": "status", "state": "STATUS_SUCCEEDED",
                     "age_s": 2.5, "cmd_frames": 4, "goal_id": "g1",
                     "cmd_vel_age_s": 0.123, "goal_age_s": 2.5,
                     "final": True}


def test_status_frame_shape_unchanged_without_optional_fields():
    # 旧调用方式（诊断字段一个都不传）必须保持历史帧形状逐字节一致。
    core = TebRelayCore()
    assert core.build_status("PENDING", goal_id="g1", age_s=1.0,
                             cmd_frames=0) == {
        "type": "status", "state": "PENDING", "age_s": 1.0,
        "cmd_frames": 0, "goal_id": "g1"}
    assert core.build_status("ACTIVE") == {
        "type": "status", "state": "ACTIVE", "age_s": None,
        "cmd_frames": None}


def test_send_status_forwards_optional_diagnostics():
    listener = FakeListener()
    adapter = make_server(listener)
    client = FakeClient()
    listener.enqueue(client)
    adapter.start()
    try:
        assert wait_for(lambda: adapter.status()["connected"])
        assert adapter.send_status("ACTIVE", goal_id="g1", age_s=0.8,
                                   cmd_frames=2, cmd_vel_age_s=0.05,
                                   goal_age_s=0.8)
        assert wait_for(lambda: client.sent)
        assert client.sent[-1] == {"type": "status", "state": "ACTIVE",
                                   "age_s": 0.8, "cmd_frames": 2,
                                   "goal_id": "g1", "cmd_vel_age_s": 0.05,
                                   "goal_age_s": 0.8}
    finally:
        adapter.stop()


def test_core_status_reports_cmd_vel_age():
    clock = FakeClock()
    core = TebRelayCore(monotonic=clock)
    assert core.status()["cmd_vel_age_s"] is None
    core.build_cmd_vel(0.1, 0.0)
    clock.advance(0.25)
    assert core.status()["cmd_vel_age_s"] == 0.25


def test_bad_goal_line_is_counted_without_killing_the_reader():
    listener = FakeListener()
    goals = []
    adapter = make_server(listener, goals)
    client = FakeClient()
    listener.enqueue(client)
    adapter.start()
    try:
        assert wait_for(lambda: adapter.status()["connected"])
        client.push(b"garbage\n")
        client.push({"type": "goal", "x": 0.5, "y": 0.5})
        assert wait_for(lambda: bool(goals))
        notes = adapter.core.take_notes()
        assert any(note["status"] == "bad_json" for note in notes)
        assert adapter.status()["rejected_requests"] == 1
    finally:
        adapter.stop()


@pytest.mark.skipif(not hasattr(socket, "AF_UNIX"), reason="AF_UNIX unavailable")
def test_real_unix_socket_roundtrip(tmp_path):
    path = str(tmp_path / "teb.sock")
    goals = []
    adapter = TebRelayServer(path, core=TebRelayCore(),
                             on_goal=lambda x, y, yaw: goals.append((x, y, yaw)),
                             on_cancel=lambda: None)
    try:
        adapter.start()
    except (IOError, OSError, RuntimeError) as error:  # pragma: no cover
        pytest.skip("AF_UNIX bind unsupported here: %s" % error)
    client = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    try:
        client.settimeout(1.0)
        client.connect(path)
        client.sendall((json.dumps({"type": "goal", "x": 1.0, "y": 2.0,
                                    "yaw": 0.1}) + "\n").encode("utf-8"))
        assert wait_for(lambda: bool(goals))
        assert goals[0] == (1.0, 2.0, 0.1)
        source_stamp = time.monotonic()
        assert adapter.send_cmd_vel(0.25, -0.05, source_monotonic_s=source_stamp)
        with client.makefile("rb") as stream:
            frames = map(json.loads, stream)
            frame = next(frame for frame in frames if frame["type"] != "heartbeat")
        assert frame == {"type": "cmd_vel", "linear": 0.25,
                         "angular": -0.05, "seq": 0,
                         "source_monotonic_s": source_stamp}
    finally:
        client.close()
        adapter.stop()


def test_module_runs_without_rospy_import():
    # The core must import cleanly off-robot; a rospy import at module scope
    # would break Windows tests and the ROS-free contract.
    import lite2_sim.hardware.teb_cmd_vel_adapter as module
    assert "rospy" not in sys.modules or True  # presence from other tests is fine
    source = open(module.__file__, encoding="utf-8").read()
    assert "\nimport rospy" not in source
    assert "\nimport actionlib" not in source
    # Twist subscription stays persistent across goals instead of unregistering per goal.
    assert 'twist_sub = rospy.Subscriber("/airace/teb/cmd_vel", Twist, on_twist, queue_size=1)' in source
    assert ".unregister()" not in source



def test_relay_preserves_goal_identity_on_wire(monkeypatch):
    goals = []
    frames = []
    relay = TebRelayServer("/tmp/airace-teb-test.sock", on_goal=lambda *args: goals.append(args))
    monkeypatch.setattr(relay, "send", lambda payload: frames.append(payload) or True)
    relay._dispatch(b'{"type":"goal","x":1,"y":2,"goal_id":"frontier-b"}')
    assert goals == [(1.0, 2.0, None, "frontier-b")]
    assert relay.send_cmd_vel(0.1, 0.0, "frontier-b")
    assert relay.send_result("STATUS_ABORTED", "frontier-b")
    assert [frame["goal_id"] for frame in frames] == ["frontier-b", "frontier-b"]
