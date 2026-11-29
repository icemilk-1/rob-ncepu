"""外部规划器速度建议适配器：校验、时效、序列、目标下发与重连。"""
import json
import socket
import threading
import time

import pytest

from lite2_sim.onboard.planner_suggestion import PlannerSuggestion, validate_command


def test_validate_command_accepts_and_rejects():
    ok, reason, seq, linear, angular = validate_command(
        {"linear": 0.5, "angular": 0.1, "seq": 3}, 2, 1.0, 1.0)
    assert ok and seq == 3 and linear == pytest.approx(0.5)
    for message, last, why in (
            ({"linear": 0.5, "angular": 0.1, "seq": 2}, 2, "sequence_not_increasing"),
            ({"linear": float("nan"), "angular": 0.0, "seq": 3}, 2, "nonfinite"),
            ({"linear": 2.0, "angular": 0.0, "seq": 3}, 2, "linear_out_of_range"),
            ({"linear": -0.8, "angular": 0.0, "seq": 3}, 2, "reverse_out_of_range"),
            ({"linear": 0.1, "angular": -2.0, "seq": 3}, 2, "angular_out_of_range"),
            ({"linear": "x", "angular": 0.0, "seq": 3}, 2, "bad_fields")):
        ok, reason, _, _, _ = validate_command(message, last, 1.0, 1.0, -0.5)
        assert not ok and reason == why


class FakeSocket:
    def __init__(self):
        self.inbox = []
        self.sent = []
        self.connected = True

    def settimeout(self, timeout):
        pass

    def connect(self, path):
        pass

    def sendall(self, data):
        self.sent.append(json.loads(data.decode("utf-8")))

    def recv(self, size):
        if self.inbox:
            return self.inbox.pop(0)
        raise socket.timeout()

    def close(self):
        self.connected = False

    def push(self, payload):
        self.inbox.append((json.dumps(payload) + "\n").encode("utf-8"))


def wait_for(predicate, timeout=1.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if predicate():
            return True
        time.sleep(0.01)
    return False


class BlockingSocket(FakeSocket):
    """FakeSocket whose first recv blocks until released, then raises OSError.

    Models the production race: the sending thread fails and reconnects while
    the old reader is still parked in ``recv`` on the closed FD.
    """

    def __init__(self):
        super().__init__()
        self.release = threading.Event()
        self._first = True
        self._gate = threading.Lock()

    def recv(self, size):
        with self._gate:
            first, self._first = self._first, False
        if first:
            assert self.release.wait(2.0)
            raise OSError(9, "Bad file descriptor")
        raise socket.timeout()


def test_stale_reader_error_keeps_newer_connection():
    first = BlockingSocket()
    second = FakeSocket()
    sockets = [first, second]
    clock = FakeClock()
    adapter = PlannerSuggestion("/tmp/planner-test.sock", max_linear_m_s=1.0,
                             max_angular_rad_s=1.0, stale_s=0.3, fresh_s=0.2,
                             connector=lambda timeout: sockets.pop(0),
                             monotonic=clock)
    assert adapter.connect()  # reader A parks in first.recv
    clock.advance(6.0)        # over the idle zombie threshold (5 s)
    assert adapter.send_goal(1.0, 2.0)  # silent_at_send -> reconnect to second
    assert wait_for(lambda: bool(second.sent))
    first.release.set()       # old reader now reports EBADF
    assert wait_for(lambda: first.connected is False)
    second.push({"type": "cmd_vel", "seq": 1, "linear": 0.3, "angular": 0.0})
    assert wait_for(lambda: (adapter.poll() or {}).get("linear") == 0.3)
    assert adapter.status()["connected"] is True
    adapter.close()


class FakeClock:
    """Deterministic injectable clock for the suggestion adapter."""

    def __init__(self, now=100.0):
        self.now = float(now)

    def __call__(self):
        return self.now

    def advance(self, seconds):
        self.now += float(seconds)


def make_adapter(fake, silence_reconnect_s=None, stale_s=0.3, fresh_s=0.2,
                 clock=None):
    kwargs = {}
    if clock is not None:
        kwargs["monotonic"] = clock
    return PlannerSuggestion("/tmp/planner-test.sock", max_linear_m_s=1.0,
                          max_angular_rad_s=1.0, stale_s=stale_s,
                          fresh_s=fresh_s, silence_reconnect_s=silence_reconnect_s,
                          connector=lambda timeout: fake, **kwargs)


def test_status_frame_is_diagnostic_and_goal_scoped():
    fake = FakeSocket()
    adapter = PlannerSuggestion("/tmp/planner-test.sock", max_linear_m_s=1.0,
                                max_angular_rad_s=1.0, stale_s=0.3, fresh_s=0.2,
                                connector=lambda timeout: fake,
                                require_goal_id=True)
    assert adapter.connect()
    assert adapter.send_goal(1.0, 2.0, goal_id="g1")
    adapter._handle_line(json.dumps({
        "type": "status", "state": "PENDING", "age_s": 1.5,
        "cmd_frames": 0, "goal_id": "g1"}).encode())
    assert adapter.status()["last_status"]["state"] == "PENDING"
    # 旧目标的状态帧不得覆盖当前目标
    adapter._handle_line(json.dumps({
        "type": "status", "state": "CANCELLED", "age_s": 9.0,
        "cmd_frames": 3, "goal_id": "old"}).encode())
    assert adapter.status()["last_status"]["state"] == "PENDING"
    # 状态帧不刷新速度建议或看门狗
    assert adapter.poll()["waiting"] is True
    adapter.close()


def test_poll_returns_fresh_command_and_rejects_bad_sequences():
    fake = FakeSocket()
    adapter = make_adapter(fake)
    assert adapter.connect()
    fake.push({"type": "cmd_vel", "seq": 1, "linear": 0.4, "angular": 0.05})
    assert wait_for(lambda: (adapter.poll() or {}).get("linear") == 0.4)
    command = adapter.poll()
    assert command["linear"] == pytest.approx(0.4)
    fake.push({"type": "cmd_vel", "seq": 1, "linear": 0.9, "angular": 0.0})
    assert wait_for(lambda: adapter.status()["rejected"] >= 1)
    assert adapter.poll()["linear"] == pytest.approx(0.4)
    adapter.close()


def test_actionable_result_age_gate_uses_injected_clock():
    fake = FakeSocket()
    clock = FakeClock()
    adapter = make_adapter(fake, clock=clock)
    assert adapter.connect()
    fake.push({"type": "result", "status": "goal_rejected"})
    assert wait_for(lambda: adapter.status()["result_pending"] is True)
    clock.advance(0.5)  # 仍在 max_age=1.0 内
    result = adapter.take_actionable_result(1.0)
    assert result and result["status"] == "goal_rejected"
    fake.push({"type": "result", "status": "goal_rejected"})
    assert wait_for(lambda: adapter.status()["result_pending"] is True)
    clock.advance(2.0)  # 超过 max_age
    assert adapter.take_actionable_result(1.0) is None
    notes = adapter.take_notes()
    assert any(note.get("status") == "result_expired" for note in notes)
    adapter.close()


def test_poll_holds_zero_outside_fresh_window():
    fake = FakeSocket()
    clock = FakeClock()
    adapter = make_adapter(fake, stale_s=0.2, fresh_s=0.1, clock=clock)
    assert adapter.connect()
    fake.push({"type": "cmd_vel", "seq": 1, "linear": 0.4, "angular": 0.0})
    assert wait_for(lambda: (adapter.poll() or {}).get("linear") == 0.4)
    clock.advance(0.13)   # 超过 fresh(0.1)，未到 stale(0.2)
    assert adapter.poll() is None
    clock.advance(0.12)   # 超过 stale(0.2)
    assert adapter.poll() is None
    adapter.close()


def test_sequence_baseline_resets_on_reconnect():
    fake = FakeSocket()
    adapter = make_adapter(fake)
    assert adapter.connect()
    fake.push({"type": "cmd_vel", "seq": 5, "linear": 0.2, "angular": 0.0})
    assert wait_for(lambda: (adapter.poll() or {}).get("linear") == 0.2)
    fake.inbox.append(b"")  # relay restarts -> stream closes
    assert wait_for(lambda: adapter.status()["connected"] is False)
    adapter._last_connect_attempt = 0.0
    assert adapter.connect()
    fake.push({"type": "cmd_vel", "seq": 1, "linear": 0.3, "angular": 0.0})
    assert wait_for(lambda: (adapter.poll() or {}).get("linear") == 0.3)
    assert adapter.poll()["linear"] == pytest.approx(0.3)
    adapter.close()


def test_idle_zombie_connection_reconnects_before_sending_goal():
    fake = FakeSocket()
    clock = FakeClock()
    adapter = make_adapter(fake, silence_reconnect_s=0.2, clock=clock)
    assert adapter.connect()
    adapter.set_active(False)  # tick 在 idle 期每拍会这样调用
    clock.advance(0.3)         # 超过 silence 窗口，且没有任何帧
    assert adapter.send_goal(1.0, 2.0)
    assert fake.sent and fake.sent[-1]["type"] == "goal"
    notes = adapter.take_notes()
    assert any(note.get("status") == "silent_at_send" for note in notes)
    adapter.close()


def test_terminal_result_disarms_watchdog():
    fake = FakeSocket()
    clock = FakeClock()
    adapter = make_adapter(fake, silence_reconnect_s=0.2, clock=clock)
    assert adapter.connect()
    adapter.set_active(True)
    fake.push({"type": "result", "status": "STATUS_ABORTED"})
    assert wait_for(lambda: adapter.status()["result"] is not None)
    # 结果已终态：活跃期超过窗口无帧，也不应触发 silent_connection 断连
    clock.advance(0.3)
    assert adapter.status()["connected"] is True
    # 新目标重新武装；窗口已过，reader 下一拍 timeout 即触发断开
    assert adapter.send_goal(0.5, 0.5)
    assert wait_for(lambda: adapter.status()["connected"] is False, timeout=2.0)
    adapter.close()


def test_reconnect_grace_returns_waiting_zero_not_stale():
    fake = FakeSocket()
    adapter = make_adapter(fake, clock=FakeClock())
    assert adapter.connect()
    # 健康重连：尚无任何帧，但处于宽限期内
    suggestion = adapter.poll()
    assert suggestion is not None and suggestion.get("waiting") is True
    assert suggestion["linear"] == 0.0 and suggestion["angular"] == 0.0
    fake.push({"type": "cmd_vel", "seq": 1, "linear": 0.25, "angular": 0.0})
    assert wait_for(lambda: (adapter.poll() or {}).get("linear") == 0.25)
    adapter.close()


def test_send_goal_rearms_first_frame_grace():
    fake = FakeSocket()
    clock = FakeClock()
    adapter = make_adapter(fake, clock=clock)
    assert adapter.connect()
    clock.advance(1.0)  # 连接宽限（0.6 s）已过，仍无帧
    assert adapter.poll() is None
    assert adapter.send_goal(1.0, 2.0)
    suggestion = adapter.poll()
    assert suggestion is not None and suggestion.get("waiting") is True
    assert suggestion.get("goal_waiting") is True
    assert suggestion["linear"] == 0.0 and suggestion["angular"] == 0.0
    clock.advance(adapter.goal_grace_s + 0.1)  # 目标宽限过期后仍无帧
    assert adapter.poll() is None
    adapter.close()


def test_new_goal_never_emits_old_frame_even_if_still_fresh():
    # fail-open 红线：send_goal 时仍处于 fresh 窗口的旧目标帧不得当成本
    # 目标的首帧外送；宽限期内只能见到显式零建议。
    fake = FakeSocket()
    clock = FakeClock()
    adapter = make_adapter(fake, clock=clock)
    assert adapter.connect()
    fake.push({"type": "cmd_vel", "seq": 1, "linear": 0.4, "angular": 0.0})
    assert wait_for(lambda: (adapter.poll() or {}).get("linear") == 0.4)
    clock.advance(0.05)  # 旧帧仍在 fresh 窗口内
    assert adapter.send_goal(1.0, 2.0)
    suggestion = adapter.poll()
    assert suggestion is not None and suggestion.get("goal_waiting") is True
    assert suggestion["linear"] == 0.0 and suggestion["angular"] == 0.0
    adapter.close()


def test_goal_grace_ends_once_first_goal_frame_accepted():
    # 运动期语义：本目标首帧接管后宽限立即结束；随后停发时须快速返回
    # None（交给 teb_suggestion_stale 回零+暂停），不被宽限掩盖。
    fake = FakeSocket()
    clock = FakeClock()
    adapter = make_adapter(fake, clock=clock)
    assert adapter.connect()
    assert adapter.send_goal(1.0, 2.0)
    fake.push({"type": "cmd_vel", "seq": 2, "linear": 0.3, "angular": 0.0})
    assert wait_for(lambda: (adapter.poll() or {}).get("linear") == 0.3)
    clock.advance(0.5)  # 超过 fresh，仍处于 6 s 宽限窗口内
    assert adapter.poll() is None
    adapter.close()


def test_first_goal_frame_after_long_planning_latency_is_accepted():
    # 现场轨迹：外部规划器规划 2–5 s 才发首帧；宽限内不得判 stale，首帧到达即接管。
    fake = FakeSocket()
    clock = FakeClock()
    adapter = make_adapter(fake, clock=clock)
    assert adapter.connect()
    assert adapter.send_goal(1.0, 2.0)
    clock.advance(5.0)
    suggestion = adapter.poll()
    assert suggestion is not None and suggestion.get("goal_waiting") is True
    fake.push({"type": "cmd_vel", "seq": 2, "linear": 0.2, "angular": 0.0})
    assert wait_for(lambda: (adapter.poll() or {}).get("linear") == 0.2)
    adapter.close()


def test_failed_send_goal_does_not_rearm_grace():
    class BrokenSend(FakeSocket):
        def sendall(self, data):
            raise OSError("broken pipe")

    fake = BrokenSend()
    clock = FakeClock()
    adapter = make_adapter(fake, clock=clock)
    assert adapter.connect()
    clock.advance(1.0)  # 连接宽限已过
    assert adapter.poll() is None
    assert not adapter.send_goal(1.0, 2.0)
    assert adapter.poll() is None  # 发送失败不重开宽限
    adapter.close()


def test_silent_connection_triggers_reconnect():
    fake = FakeSocket()
    clock = FakeClock()
    adapter = make_adapter(fake, silence_reconnect_s=0.2, clock=clock)
    assert adapter.connect()
    # 非活跃期不计时：超过窗口也不断开
    adapter.set_active(False)
    clock.advance(0.3)
    assert adapter.status()["connected"] is True
    # 活跃期才触发僵尸判定（reader 在自己的 timeout 分支检查）
    adapter.set_active(True)
    assert wait_for(lambda: adapter.status()["connected"] is False, timeout=2.0)
    notes = adapter.take_notes()
    assert any(note.get("status") == "silent_connection" and
               note.get("source") == "transport" for note in notes)
    adapter._last_connect_attempt = 0.0
    assert adapter.ensure_connected()
    fake.push({"type": "cmd_vel", "seq": 1, "linear": 0.2, "angular": 0.0})
    assert wait_for(lambda: adapter.poll() is not None)
    adapter.close()


def test_heartbeat_does_not_refresh_velocity():
    fake = FakeSocket()
    clock = FakeClock()
    adapter = make_adapter(fake, silence_reconnect_s=5., clock=clock)
    assert adapter.connect()
    try:
        adapter.set_active(True)
        fake.push({"type": "cmd_vel", "seq": 1, "linear": .2, "angular": 0.})
        assert wait_for(lambda: adapter.status()["messages"] == 1)
        clock.advance(1.)
        fake.push({"type": "heartbeat"})
        assert wait_for(lambda: not fake.inbox)
        assert adapter.poll() is None
        assert adapter.status()["connected"] is True
        assert adapter.status()["messages"] == 1
    finally:
        adapter.close()


def test_transport_failure_becomes_transport_note():
    fake = FakeSocket()
    adapter = make_adapter(fake)
    assert adapter.connect()
    fake.inbox.append(b"")  # relay closed the stream
    assert wait_for(lambda: adapter.status()["connected"] is False)
    notes = adapter.take_notes()
    assert notes and notes[-1]["source"] == "transport"
    assert notes[-1]["status"] == "relay_closed"
    adapter.close()


def test_non_gate_result_becomes_note_not_gate_slot():
    fake = FakeSocket()
    adapter = make_adapter(fake)
    assert adapter.connect()
    fake.push({"type": "result", "status": "STATUS_ABORTED"})
    assert wait_for(lambda: adapter.status()["result"] is not None)
    assert adapter.take_result() is None          # 门禁槽保持空
    notes = adapter.take_notes()
    assert [note["status"] for note in notes] == ["STATUS_ABORTED"]
    assert adapter.take_notes() == []             # 已消费
    adapter.close()


def test_benign_result_does_not_overwrite_pending_rejection():
    fake = FakeSocket()
    adapter = make_adapter(fake)
    assert adapter.connect()
    fake.push({"type": "result", "status": "goal_rejected"})
    assert wait_for(lambda: adapter.status()["result_pending"] is True)
    fake.push({"type": "result", "status": "cancel_requested"})
    assert wait_for(lambda: adapter.status()["result"]["status"]
                    == "cancel_requested")
    # 门禁槽仍保留拒绝；只读副本展示最新事件
    result = adapter.take_result()
    assert result and result["status"] == "goal_rejected"
    assert adapter.status()["result_pending"] is False
    adapter.close()


def test_status_keeps_last_result_after_destructive_take():
    fake = FakeSocket()
    adapter = make_adapter(fake)
    assert adapter.connect()
    fake.push({"type": "result", "status": "goal_rejected"})
    assert wait_for(lambda: adapter.status()["result"] is not None)
    result = adapter.take_result()
    assert result and result["status"] == "goal_rejected"
    # take 之后 status 仍保留只读副本（诊断不被抽干）
    assert adapter.status()["result"]["status"] == "goal_rejected"
    assert adapter.status()["result_pending"] is False
    adapter.close()


def test_send_goal_and_reconnect_after_relay_close():
    fake = FakeSocket()
    adapter = make_adapter(fake)
    assert adapter.connect()
    assert adapter.send_goal(1.0, 2.0, 0.3)
    assert fake.sent[-1] == {"type": "goal", "x": 1.0, "y": 2.0, "yaw": 0.3}
    fake.inbox.append(b"")  # relay closed the stream
    assert wait_for(lambda: adapter.status()["connected"] is False)
    adapter._last_connect_attempt = 0.0  # bypass the 1 s reconnect throttle
    assert adapter.send_goal(0.5, 0.5)
    assert fake.sent[-1]["x"] == 0.5
    assert adapter.cancel()
    assert fake.sent[-1] == {"type": "cancel"}
    adapter.close()



def test_replaced_goal_ignores_delayed_velocity_and_result():
    sock = FakeSocket()
    adapter = PlannerSuggestion("/tmp/planner-test.sock", require_goal_id=True,
                                connector=lambda timeout: sock, monotonic=FakeClock())

    def receive(kind, goal_id, **fields):
        message = dict(type=kind, goal_id=goal_id, **fields)
        adapter._handle_line(json.dumps(message).encode("utf-8"))

    try:
        assert adapter.send_goal(1.0, 0.0)
        previous = sock.sent[-1]["goal_id"]
        receive("cmd_vel", previous, seq=0, linear=0.2, angular=0.0)
        assert adapter.poll()["linear"] == 0.2

        assert adapter.cancel()
        assert adapter.send_goal(2.0, 0.0)
        current = sock.sent[-1]["goal_id"]
        assert current != previous
        receive("cmd_vel", previous, seq=1, linear=0.3, angular=0.0)
        receive("result", previous, status="goal_rejected")
        assert adapter.poll()["waiting"]
        assert adapter.take_actionable_result(2.0) is None

        receive("cmd_vel", current, seq=2, linear=0.1, angular=0.0)
        assert adapter.poll()["linear"] == 0.1
        receive("result", current, status="STATUS_ABORTED")
        result = adapter.take_actionable_result(2.0)
        assert result["goal_id"] == current and result["status"] == "STATUS_ABORTED"
    finally:
        adapter.close()


def test_teb_rejects_queued_velocity_and_requires_a_same_host_source_clock():
    clock = FakeClock()
    fake = FakeSocket()
    client = PlannerSuggestion("/tmp/planner-test.sock", connector=lambda _: fake,
                               monotonic=clock, fresh_s=0.2, require_goal_id=True,
                               require_source_stamp=True)
    assert client.connect()
    try:
        assert client.send_goal(1.0, 2.0, goal_id="corridor")
        clock.advance(1.0)
        frame = dict(type="cmd_vel", goal_id="corridor", linear=0.1, angular=0.0)
        for seq, stamp, expected in (
            (0, 100.0, "stale_source_stamp"),
            (1, None, "invalid_source_stamp"),
            (2, 102.0, "invalid_source_stamp"),
        ):
            client._handle_line(json.dumps(dict(frame, seq=seq, source_monotonic_s=stamp)).encode())
            assert client.status()["last_error"] == expected
            suggestion = client.poll()
            assert suggestion is None or suggestion["linear"] == 0.0
        client._handle_line(json.dumps(dict(frame, seq=3, source_monotonic_s=100.9)).encode())
        assert abs(client.poll()["age_s"] - 0.1) < 1e-9
        clock.advance(0.15)
        assert client.poll() is None
    finally:
        client.close()


def test_global_plan_is_scoped_to_active_goal_and_never_refreshes_velocity():
    clock = FakeClock()
    fake = FakeSocket()
    client = PlannerSuggestion("/tmp/planner-test.sock", connector=lambda _: fake,
                               monotonic=clock, require_goal_id=True)
    assert client.connect()
    try:
        assert client.send_goal(1.0, 2.0, goal_id="a")
        points = [[0.0, 0.0], [1.0, 2.0]]
        client._handle_line(json.dumps(dict(type="global_plan", goal_id="a", points=points)).encode())
        assert client.global_plan() == points
        assert client.poll()["waiting"]
        assert client.send_goal(2.0, 3.0, goal_id="b")
        client._handle_line(json.dumps(dict(type="global_plan", goal_id="a", points=points)).encode())
        assert client.global_plan() is None
    finally:
        client.close()


# ---------------------------------------------------------------- 到点完成宽限
def _goal_adapter(clock, result_grace_s=None, **kwargs):
    fake = FakeSocket()
    kwargs.setdefault("stale_s", 0.3)
    kwargs.setdefault("fresh_s", 0.2)
    adapter = PlannerSuggestion("/tmp/planner-test.sock", require_goal_id=True,
                                connector=lambda timeout: fake, monotonic=clock,
                                result_grace_s=result_grace_s, **kwargs)
    return adapter, fake


def test_result_grace_auto_and_explicit_configuration():
    clock = FakeClock()
    # 0/None = 自动 min(2.0, max(1.0, 3×stale_s))：stale 0.3 → 1.0。
    adapter, _ = _goal_adapter(clock)
    assert adapter.result_grace_s == pytest.approx(1.0)
    adapter.close()
    clock = FakeClock()
    adapter, _ = _goal_adapter(clock, result_grace_s=0.4)
    assert adapter.result_grace_s == pytest.approx(0.4)
    adapter.close()
    clock = FakeClock()
    adapter, _ = _goal_adapter(clock, stale_s=1.0)
    assert adapter.result_grace_s == pytest.approx(2.0)  # 3×1.0 钳到上限
    adapter.close()


def test_terminal_status_arms_result_grace_and_waits_for_result():
    clock = FakeClock()
    adapter, fake = _goal_adapter(clock)
    try:
        assert adapter.connect()
        assert adapter.send_goal(1.0, 0.0, goal_id="g1")
        fake.push({"type": "cmd_vel", "seq": 1, "linear": 0.3,
                   "angular": 0.0, "goal_id": "g1"})
        assert wait_for(lambda: (adapter.poll() or {}).get("linear") == 0.3)
        clock.advance(0.5)  # 终态 status 晚于最后一帧 0.5 s 才到
        adapter._handle_line(json.dumps({
            "type": "status", "state": "STATUS_SUCCEEDED", "age_s": 3.0,
            "cmd_frames": 6, "cmd_vel_age_s": 0.5, "goal_age_s": 3.0,
            "final": True, "goal_id": "g1"}).encode())
        assert adapter.status()["last_status"]["cmd_vel_age_s"] == 0.5
        suggestion = adapter.poll()
        assert suggestion["waiting"] is True
        assert suggestion["result_waiting"] is True
        assert suggestion["linear"] == 0.0 and suggestion["angular"] == 0.0
        assert adapter.status()["result_grace_remaining_s"] > 0.0
        fake.push({"type": "result", "status": "STATUS_SUCCEEDED",
                   "goal_id": "g1"})
        assert wait_for(lambda: adapter.status()["result_arrived"] is True)
        assert adapter.status()["result_grace_remaining_s"] == 0.0
        clock.advance(6.0)  # 连接宽限也早已过去
        assert adapter.poll() is None
    finally:
        adapter.close()


def test_terminal_status_without_frames_does_not_arm_grace():
    clock = FakeClock()
    adapter, _ = _goal_adapter(clock)
    try:
        assert adapter.connect()
        assert adapter.send_goal(1.0, 0.0, goal_id="g1")
        adapter._handle_line(json.dumps({
            "type": "status", "state": "STATUS_SUCCEEDED",
            "cmd_frames": 0, "cmd_vel_age_s": 0.0,
            "goal_id": "g1"}).encode())
        assert adapter.status()["result_grace_remaining_s"] == 0.0
        assert "result_waiting" not in adapter.poll()
    finally:
        adapter.close()


def test_result_grace_expires_without_result():
    clock = FakeClock()
    adapter, fake = _goal_adapter(clock)
    try:
        assert adapter.connect()
        assert adapter.send_goal(1.0, 0.0, goal_id="g1")
        fake.push({"type": "cmd_vel", "seq": 1, "linear": 0.3,
                   "angular": 0.0, "goal_id": "g1"})
        assert wait_for(lambda: (adapter.poll() or {}).get("linear") == 0.3)
        adapter._handle_line(json.dumps({
            "type": "status", "state": "STATUS_ABORTED", "cmd_frames": 2,
            "cmd_vel_age_s": 0.1, "goal_id": "g1"}).encode())
        clock.advance(adapter.result_grace_s + 0.1)  # 宽限到期仍无 result
        assert adapter.poll() is None
        assert adapter.status()["result_grace_remaining_s"] == 0.0
    finally:
        adapter.close()


def test_late_terminal_status_after_result_cannot_rearm_grace():
    clock = FakeClock()
    adapter, fake = _goal_adapter(clock)
    try:
        assert adapter.connect()
        assert adapter.send_goal(1.0, 0.0, goal_id="g1")
        fake.push({"type": "cmd_vel", "seq": 1, "linear": 0.3,
                   "angular": 0.0, "goal_id": "g1"})
        assert wait_for(lambda: (adapter.poll() or {}).get("linear") == 0.3)
        adapter._handle_line(json.dumps({
            "type": "status", "state": "STATUS_SUCCEEDED", "cmd_frames": 3,
            "cmd_vel_age_s": 0.1, "goal_id": "g1"}).encode())
        adapter._handle_line(json.dumps({
            "type": "result", "status": "STATUS_SUCCEEDED",
            "goal_id": "g1"}).encode())
        assert wait_for(lambda: adapter.status()["result_arrived"] is True)
        clock.advance(0.2)
        adapter._handle_line(json.dumps({
            "type": "status", "state": "STATUS_SUCCEEDED", "cmd_frames": 3,
            "cmd_vel_age_s": 0.3, "goal_id": "g1"}).encode())
        assert adapter.status()["result_grace_remaining_s"] == 0.0
        clock.advance(6.0)
        assert "result_waiting" not in (adapter.poll() or {})
    finally:
        adapter.close()
