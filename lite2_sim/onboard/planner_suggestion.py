"""外部规划器速度建议机载侧适配器。

TEB 适配器（``lite2_sim/hardware/teb_cmd_vel_adapter.py``）通过 Unix 流套接字输出速度建议；本客户端：
- 连接适配器套接字（断线后每秒最多重连一次）；
- 发送 GOTO 目标 / 取消；
- 读取 ``{"type":"cmd_vel",...}`` 与 ``{"type":"result",...}`` 行；
- 只接受有限、限幅内、序列严格递增、且在时效窗口内的建议。

安全契约：本模块只产生"建议"。它不发布任何速度，最终输出仍由
SafetyCore → OnboardExecutionTransport → 桥租约/watchdog 决定；建议过期
时调用方必须回零（由 OnboardNode._fault 的 ``teb_suggestion_stale`` 负责）。
"""
from __future__ import annotations

import json
import math
import socket
import threading
import time
from collections import deque
from uuid import uuid4

#: 只有这些动作结果会进入"门禁槽"（_result）；其余状态只进只读副本，
#: 避免 cancel_requested 等良性事件在故障抑制窗口里冲掉待处理的拒绝。
RESULT_GATE_STATUSES = ("goal_rejected", "action_server_unavailable", "goal_handler_error")
GOAL_FAILURE_STATUSES = ("STATUS_ABORTED", "STATUS_REJECTED", "STATUS_LOST", "STATUS_PREEMPTED", "STATUS_RECALLED")
#: 到点终态（会武装完成宽限，等待动作 result）。CANCELLED 是主动取消，不在此列。
TERMINAL_STATUSES = ("STATUS_SUCCEEDED", "STATUS_ABORTED", "STATUS_REJECTED",
                     "STATUS_PREEMPTED", "STATUS_RECALLED", "STATUS_LOST")


def validate_command(message, last_seq, max_linear_m_s, max_angular_rad_s,
                     min_linear_m_s=None):
    """Return (ok, reason, seq, linear, angular) for one cmd_vel message."""
    if not isinstance(message, dict):
        return False, "not_an_object", last_seq, 0.0, 0.0
    try:
        linear = float(message.get("linear"))
        angular = float(message.get("angular"))
        seq = int(message.get("seq"))
    except (TypeError, ValueError):
        return False, "bad_fields", last_seq, 0.0, 0.0
    if not (math.isfinite(linear) and math.isfinite(angular)):
        return False, "nonfinite", last_seq, 0.0, 0.0
    if seq <= last_seq:
        return False, "sequence_not_increasing", last_seq, 0.0, 0.0
    if abs(linear) > float(max_linear_m_s) + 1e-6:
        return False, "linear_out_of_range", seq, 0.0, 0.0
    if min_linear_m_s is not None and linear < float(min_linear_m_s) - 1e-6:
        return False, "reverse_out_of_range", seq, 0.0, 0.0
    if abs(angular) > float(max_angular_rad_s) + 1e-6:
        return False, "angular_out_of_range", seq, 0.0, 0.0
    return True, "", seq, linear, angular


class PlannerSuggestion:
    """Threaded client for the external planner cmd_vel adapter."""

    def __init__(self, socket_path, max_linear_m_s=1.0, max_reverse_m_s=None,
                 max_angular_rad_s=1.0, stale_s=0.3, fresh_s=0.2,
                 silence_reconnect_s=None, goal_grace_s=None,
                 connector=None, monotonic=None, require_goal_id=False,
                 require_source_stamp=False, result_grace_s=None):
        self.socket_path = str(socket_path)
        # 可注入时钟：生产用 time.monotonic，测试注入假时钟后可确定性推进，
        # 避免依赖真实 sleep 或伪造内部状态（2026-11-22 测试约定）。
        self._monotonic = monotonic if callable(monotonic) else time.monotonic
        self.max_linear_m_s = float(max_linear_m_s)
        self.max_reverse_m_s = (-float(max_linear_m_s) if max_reverse_m_s is None
                                else -abs(float(max_reverse_m_s)))
        self.max_angular_rad_s = float(max_angular_rad_s)
        self.stale_s = float(stale_s)
        # 防御性钳制：fresh 窗口不应大于 stale，否则 poll() 先判 stale，
        # fresh 分支成为死代码（方向仍是回零，但语义会误导排障）。
        self.fresh_s = min(max(0.0, float(fresh_s)), self.stale_s)
        # 静默连接自愈：relay 被 FORCE_START 接管后，旧 AF_UNIX 连接仍连在
        # 僵尸实例上（unlink 只删路径名）。阈值独立于 fresh/stale：
        # 前者是"建议是否可用"，这里是"对端是否已死"。0/None = 自动。
        silence = float(silence_reconnect_s or 0.0)
        self.silence_s = (silence if silence > 0.0
                          else max(self.stale_s * 10.0, 5.0))
        # 重连宽限：connect() 会清空"最近收帧"时间，若立刻按 stale 判定，
        # 每次健康重连都会先暂停一次任务。首帧到达前的宽限期内 poll() 返回
        # "等待首帧"的零建议（而非 None），不触发 stale 门禁。
        self.grace_s = min(max(self.stale_s * 2.0, 0.5), self.silence_s)
        # 目标启动宽限（与连接宽限解耦）：外部规划器接受目标后到第一帧 cmd_vel
        # 现场实测 2–5 s，上面的 grace_s 只覆盖"重连后首帧"，不能复用。
        # 默认 6.0 s = 现场上界 + 1 s 余量，并刻意小于 custom 状态机
        # nav.stuck_timeout_s（默认 8 s）——宽限期间车不动，不能先被
        # stuck 判定抢跑。显式传值时不按 silence_s 钳制（silence 配短时
        # 钳制会退化回连接宽限量级，即 2026-11-23 现场缺陷）。
        self.goal_grace_s = (max(0.0, float(goal_grace_s))
                             if goal_grace_s is not None
                             else max(6.0, self.grace_s))
        # 到点完成宽限：TEB 正常停车后会先出现终态 status、动作 result 晚到。
        # 宽限内 poll() 返回"等待结果"的零建议（不判 stale），result 一到即收口。
        # 0/None = 自动：min(2.0, max(1.0, 3×stale_s))。
        grace_cfg = float(result_grace_s or 0.0)
        self.result_grace_s = (grace_cfg if grace_cfg > 0.0
                               else min(2.0, max(1.0, 3.0 * self.stale_s)))
        self._global_plan = None
        self._require_goal_id = require_goal_id
        self._require_source_stamp = require_source_stamp
        self._goal_id = None
        self._goal_sent_at = 0.0
        self._goal_grace_until = 0.0
        self._result_grace_until = 0.0
        self._result_arrived = False
        self._connected_at = 0.0
        self._last_rx_monotonic = 0.0
        self._active = False
        # 收到任何动作终态结果后停表：外部规划器结束后不再发布 cmd_vel，
        # 继续按"活跃期无帧"判僵尸会每 ~5 s 反复断连刷噪声；
        # 下一次 send_goal 重新武装。
        self._watchdog_armed = True
        self._connector = connector
        self._lock = threading.RLock()
        self._socket = None
        self._reader = None
        self._stop = threading.Event()
        self._last_connect_attempt = 0.0
        self._last_seq = -1
        self._linear = 0.0
        self._angular = 0.0
        self._received_monotonic = 0.0
        self._result = None
        self._last_result = None
        self._last_status = None
        self._notes = deque(maxlen=8)
        self._last_error = ""
        self._messages = 0
        self._rejected = 0

    # ------------------------------------------------------------------ 连接
    def _default_connect(self, timeout):
        sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        sock.settimeout(timeout)
        sock.connect(self.socket_path)
        return sock

    def connect(self, timeout=1.0) -> bool:
        with self._lock:
            if self._socket is not None:
                return True
            self._last_connect_attempt = self._monotonic()
            # relay 重启后 seq 从 0 开始；新连接必须重新建立序列基准，
            # 否则此后所有样本都会因 sequence_not_increasing 被拒。
            self._last_seq = -1
            self._global_plan = None
            self._received_monotonic = 0.0
            self._linear = 0.0
            self._angular = 0.0
            self._last_rx_monotonic = self._monotonic()
            self._connected_at = self._last_rx_monotonic
            try:
                connector = self._connector or self._default_connect
                self._socket = connector(timeout)
            except (OSError, RuntimeError) as error:
                self._last_error = "connect:%s" % error
                self._socket = None
                return False
        self._stop.clear()
        self._reader = threading.Thread(target=self._read_loop,
                                        name="planner-suggestion-reader", daemon=True)
        self._reader.start()
        return True

    def ensure_connected(self) -> bool:
        """Reconnect attempt (1 s throttled). Safe to call every tick."""
        return self._ensure_connected()

    def _ensure_connected(self) -> bool:
        with self._lock:
            if self._socket is not None:
                return True
            if self._monotonic() - self._last_connect_attempt < 1.0:
                return False
        return self.connect()

    def close(self) -> None:
        self._stop.set()
        with self._lock:
            self._global_plan = None
            sock, self._socket = self._socket, None
            reader, self._reader = self._reader, None
        if sock is not None:
            try:
                sock.close()
            except OSError:
                pass
        if reader is not None and reader is not threading.current_thread():
            reader.join(timeout=1.0)

    # ------------------------------------------------------------------ 读取
    def _read_loop(self) -> None:
        buffer = b""
        while not self._stop.is_set():
            with self._lock:
                sock = self._socket
            if sock is None:
                return
            try:
                chunk = sock.recv(4096)
            except socket.timeout:
                if (self._active and self._watchdog_armed
                        and self._last_rx_monotonic > 0.0
                        and self._monotonic() - self._last_rx_monotonic > self.silence_s):
                    # 连接开着但外部规划器活跃期长期无字节：多为僵尸适配器，
                    # 主动断开等待 _ensure_connected 重连。
                    self._fail("silent_connection", sock)
                    return
                continue
            except OSError as error:
                self._fail("recv:%s" % error, sock)
                return
            if not chunk:
                self._fail("relay_closed", sock)
                return
            self._last_rx_monotonic = self._monotonic()
            buffer += chunk
            while b"\n" in buffer:
                line, buffer = buffer.split(b"\n", 1)
                self._handle_line(line)

    def set_active(self, active: bool) -> None:
        """Only count silence while the external planner is the active suggestion source.

        注意：这里**不能**顺手重置 `_last_rx_monotonic`——reader 的看门狗
        判定本身带 `_active` 条件，重置是冗余的，且会让 `_send` 的
        idle 僵尸判定（`silent_at_send`）在非活跃期永远无法成立。
        """
        with self._lock:
            self._active = bool(active)

    def _fail(self, reason: str, sock=None) -> None:
        """Tear down the current connection after a failure.

        ``sock`` names the connection that failed. A reader whose socket has
        already been replaced (a reconnect raced with the reader waking up on
        the old FD) must not clear the new socket or stop its reader — that
        race otherwise turns every reconnect into a dead connection.
        """
        with self._lock:
            if sock is not None and self._socket is not sock:
                return
            self._last_error = reason
            age = (self._monotonic() - self._last_rx_monotonic
                   if self._last_rx_monotonic > 0 else None)
            self._notes.append({"source": "transport", "status": reason,
                                "age_s": None if age is None else round(age, 3),
                                "threshold_s": (self.silence_s
                                                if reason in ("silent_connection", "silent_at_send") else None),
                                "stamp_monotonic": self._monotonic()})
            self._global_plan = None
            current, self._socket = self._socket, None
            # 与 close() 同语义：置停止位，让旧 reader 退出；下一次 connect()
            # 会 clear 并启动新 reader，避免两个 reader 并存。
            self._stop.set()
        if current is not None:
            try:
                current.close()
            except OSError:
                pass

    def _actionable_status(self, status):
        return (status in RESULT_GATE_STATUSES
                or (self._require_goal_id
                     and (status == "STATUS_SUCCEEDED" or status in GOAL_FAILURE_STATUSES)))

    def _handle_line(self, line: bytes) -> None:
        try:
            message = json.loads(line.decode("utf-8"))
        except (UnicodeDecodeError, ValueError):
            with self._lock:
                self._rejected += 1
                self._last_error = "bad_json"
                self._notes.append({"source": "transport", "status": "bad_json",
                                    "stamp_monotonic": self._monotonic()})
            return
        kind = message.get("type") if isinstance(message, dict) else None
        if kind == "heartbeat":
            # The reader has already recorded socket activity. A heartbeat
            # cannot refresh a velocity sample or extend goal grace.
            return
        if kind == "cmd_vel":
            ok, reason, seq, linear, angular = validate_command(
                message, self._last_seq, self.max_linear_m_s,
                self.max_angular_rad_s, self.max_reverse_m_s)
            with self._lock:
                if self._require_goal_id and (
                        not self._watchdog_armed or self._goal_id is None
                        or message.get("goal_id") != self._goal_id):
                    return
                if not ok:
                    self._rejected += 1
                    self._last_error = reason
                    return
                now = self._monotonic()
                stamp = message.get("source_monotonic_s")
                self._last_seq = seq
                if stamp is None and not self._require_source_stamp:
                    stamp = now
                if (type(stamp) not in (float, int) or not 0.0 < stamp <= now):
                    self._rejected += 1
                    self._last_error = "invalid_source_stamp"
                    return
                if now - stamp > self.fresh_s or stamp < self._goal_sent_at:
                    self._rejected += 1
                    self._last_error = "stale_source_stamp"
                    return
                if stamp < self._received_monotonic:
                    self._rejected += 1
                    self._last_error = "out_of_order_source_stamp"
                    return
                self._messages += 1
                self._linear = linear
                self._angular = angular
                self._received_monotonic = stamp
                # 容器内 probe 可绕过机载 send_goal 直接下发 Action；一旦
                # 外部规划器重新发布速度，同样视为看门狗重新武装的时机。
                self._watchdog_armed = True
                self._last_error = ""
        elif kind == "global_plan":
            points = message.get("points")
            if (not isinstance(points, list) or not 1 <= len(points) <= 401
                    or any(not isinstance(p, list) or len(p) != 2
                           or any(type(v) not in (int, float) or not math.isfinite(v) for v in p)
                           for p in points)):
                return
            with self._lock:
                if self._watchdog_armed and self._goal_id is not None and message.get("goal_id") == self._goal_id:
                    self._global_plan = points
        elif kind == "status":
            entry = {"goal_id": message.get("goal_id"),
                     "state": str(message.get("state") or ""),
                     "age_s": message.get("age_s"),
                     "cmd_frames": message.get("cmd_frames"),
                     "cmd_vel_age_s": message.get("cmd_vel_age_s"),
                     "goal_age_s": message.get("goal_age_s"),
                     "final": message.get("final"),
                     "stamp_monotonic": self._monotonic()}
            with self._lock:
                if self._require_goal_id and (
                        self._goal_id is None
                        or message.get("goal_id") != self._goal_id):
                    return
                # 适配器状态只作诊断，不参与看门狗或门禁；唯一的例外是
                # 到点终态武装"完成宽限"（只放宽 result 的等待，不放宽速度）。
                self._last_status = entry
                frames = entry["cmd_frames"]
                if (entry["state"] in TERMINAL_STATUSES
                        and not self._result_arrived
                        and isinstance(frames, (int, float))
                        and not isinstance(frames, bool) and frames > 0):
                    self._result_grace_until = self._monotonic() + self.result_grace_s
        elif kind == "result":
            entry = {"status": str(message.get("status") or ""),
                     "detail": str(message.get("detail") or ""),
                     "stamp_monotonic": self._monotonic()}
            with self._lock:
                if self._require_goal_id and (self._goal_id is None or message.get("goal_id") != self._goal_id):
                    return
                # result 已到：完成宽限立即收口，晚到的终态 status 不得重新武装。
                self._result_arrived = True
                self._result_grace_until = 0.0
                if self._require_goal_id:
                    entry["goal_id"] = self._goal_id
                    self._global_plan = None
                    self._received_monotonic = 0.0
                    self._goal_grace_until = 0.0
                # 破坏性 take_result() 之外保留一份只读副本供 status/诊断。
                self._last_result = dict(entry)
                # 任何结果帧（拒绝/取消/终态）都停表：外部规划器已不再发布，
                # 避免看门狗反复断连；下一次 send_goal 重新武装。
                self._watchdog_armed = False
                # 抑制窗口内门禁可能多拍不被调用：良性结果不得覆盖拒绝槽。
                if self._actionable_status(entry["status"]):
                    self._result = entry
                else:
                    # 非门禁终态（cancel_requested/STATUS_ABORTED…）进笔记，
                    # 由主 tick 转成 info 事件，便于现场归因（只记不停车）。
                    entry["source"] = "result"
                    self._notes.append(dict(entry))

    # ------------------------------------------------------------------ 发送
    def _send(self, payload: dict) -> bool:
        if not self._ensure_connected():
            return False
        # idle 期连接可能仍挂在僵尸 inode 上：发送前若已长时间无帧，先断开
        # 重连一次再发（只重试一次）。否则目标写进僵尸、日志却记"已下发"。
        if (not self._active and self._last_rx_monotonic > 0.0
                and self._monotonic() - self._last_rx_monotonic > self.silence_s):
            self._fail("silent_at_send")
            self._last_connect_attempt = 0.0
            if not self._ensure_connected():
                return False
        data = (json.dumps(payload, separators=(",", ":")) + "\n").encode("utf-8")
        with self._lock:
            sock = self._socket
            if sock is None:
                return False
            try:
                sock.sendall(data)
                return True
            except OSError as error:
                self._last_error = "send:%s" % error
        return False

    def send_goal(self, x: float, y: float, yaw=None, *, goal_id=None) -> bool:
        payload = {"type": "goal", "x": float(x), "y": float(y)}
        if yaw is not None:
            payload["yaw"] = float(yaw)
        with self._lock:
            # 新目标：清空上一个目标的完成宽限与 result 标记。
            self._result_grace_until = 0.0
            self._result_arrived = False
            if self._require_goal_id:
                self._goal_id = payload["goal_id"] = goal_id or uuid4().hex
                self._global_plan = None
                self._received_monotonic = 0.0
                self._result = self._last_result = None
                self._last_status = None
            self._watchdog_armed = True  # 新目标重新武装看门狗
            # 先于 sendall 记录目标时刻：reader 可能在 sendall 返回后、
            # 本线程重新取锁前就处理完本目标首帧，晚记会把首帧误判为旧帧。
            prev_sent, prev_until = self._goal_sent_at, self._goal_grace_until
            now = self._monotonic()
            self._goal_sent_at = now
            self._goal_grace_until = now + self.goal_grace_s
        ok = self._send(payload)
        with self._lock:
            if ok:
                # 无帧重连场景的兜底（_received_monotonic == 0 时走连接宽限）。
                self._connected_at = self._monotonic()
            else:
                # 下发失败不重开：目标没进 relay，开着宽限会把 stale 掩盖成
                # waiting。
                self._goal_sent_at, self._goal_grace_until = prev_sent, prev_until
                self._goal_id = None
                self._global_plan = None
        return ok

    def cancel(self) -> bool:
        with self._lock:
            self._result_grace_until = 0.0
            self._result_arrived = False
            if self._require_goal_id:
                self._goal_id = None
                self._global_plan = None
                self._result = self._last_result = None
                self._last_status = None
                self._received_monotonic = 0.0
                self._goal_grace_until = 0.0
                self._watchdog_armed = False
        return self._send({"type": "cancel"})

    # ------------------------------------------------------------------ 状态
    def poll(self):
        """Return {"linear","angular","age_s"} when fresh, else None.

        重连后首帧到达前（宽限期内）返回零建议并带 ``waiting=True``，
        避免每次健康重连都触发一次 ``teb_suggestion_stale`` 暂停。

        目标启动宽限（send_goal 成功后的 goal_grace_s）内也只输出零建议：
        早于本次目标下发收到的帧既不当真（不回放上一目标的指令），也不判
        stale（外部规划器启动期本来还没有新帧）。**本目标首帧一旦被接受，宽限
        立即结束**——此后无新建议仍按原语义快速回零并交给调用方判 stale，
        不允许宽限掩盖运动期外部规划器停发。

        到点完成宽限（终态 status 已到、动作 result 未到）内同样只输出零
        建议，但带 ``result_waiting=True``；宽限过期仍无 result 才返回 None
        （交给调用方判 stale/暂停）。
        """
        with self._lock:
            now = self._monotonic()
            if self._received_monotonic > 0.0:
                age = now - self._received_monotonic
                if (age <= self.fresh_s
                        and self._received_monotonic >= self._goal_sent_at):
                    # 本目标首帧已接管：结束目标启动宽限。
                    self._goal_grace_until = 0.0
                    return {"linear": self._linear, "angular": self._angular,
                            "age_s": age}
                if now >= self._goal_grace_until:
                    if now < self._result_grace_until:
                        return self._result_waiting(age)
                    return None
                # 宽限内但尚无本目标的新鲜帧：继续只发零建议。
            if now < self._goal_grace_until:
                return {"linear": 0.0, "angular": 0.0, "waiting": True,
                        "goal_waiting": True,
                        "age_s": round(max(0.0, now - self._goal_sent_at), 3)}
            if now < self._result_grace_until:
                return self._result_waiting(None)
            if (self._connected_at > 0.0
                    and now - self._connected_at <= self.grace_s):
                return {"linear": 0.0, "angular": 0.0, "waiting": True,
                        "age_s": now - self._connected_at}
            return None

    def _result_waiting(self, age):
        """Zero suggestion for the completion grace; never a velocity."""
        if age is None:
            age = self._monotonic() - self._goal_sent_at
        return {"linear": 0.0, "angular": 0.0, "waiting": True,
                "result_waiting": True,
                "age_s": round(max(0.0, age), 3)}

    def take_result(self):
        with self._lock:
            result, self._result = self._result, None
            return result

    def take_actionable_result(self, max_age_s):
        """Consume the gate slot and return it only when it is still actionable.

        时效判定必须留在适配器内部（与 stamp 同一时钟域，可用注入时钟做
        FakeClock 测试）；外部不得拿 `stamp_monotonic` 与自己的墙钟相减。
        过期结果只记 note（`result_expired`，不进门禁）。
        """
        with self._lock:
            result, self._result = self._result, None
            if not result:
                return None
            if not self._actionable_status(result.get("status")):
                return None
            stamp = result.get("stamp_monotonic")
            now = self._monotonic()
            if (not isinstance(stamp, (int, float))
                    or now - float(stamp) > float(max_age_s)):
                age = (None if not isinstance(stamp, (int, float))
                       else round(now - float(stamp), 3))
                self._notes.append({"source": "result",
                                    "status": "result_expired",
                                    "age_s": age,
                                    "threshold_s": float(max_age_s),
                                    "stamp_monotonic": now})
                return None
            return result

    def discard_result(self):
        """Drop a pending action result (new goal / halt)：防止跨目标残留。"""
        with self._lock:
            self._result = None
            self._result_grace_until = 0.0
            self._result_arrived = False

    def take_notes(self):
        """Return and clear non-gate result notes (observability only)."""
        with self._lock:
            notes = list(self._notes)
            self._notes.clear()
            return notes

    def global_plan(self):
        with self._lock:
            return self._global_plan

    def status(self) -> dict:
        with self._lock:
            now = self._monotonic()
            age = (now - self._received_monotonic
                   if self._received_monotonic > 0 else None)
            return {
                "enabled": True,
                "connected": self._socket is not None,
                "socket_path": self.socket_path,
                "messages": self._messages,
                "rejected": self._rejected,
                "last_seq": self._last_seq,
                "goal_id": self._goal_id,
                "age_s": None if age is None else round(age, 3),
                # >0 表示 relay 已收到目标、正在等本目标首帧（目标启动宽限）。
                "goal_grace_remaining_s": round(
                    max(0.0, self._goal_grace_until - now), 3),
                "last_goal_age_s": (None if self._goal_sent_at <= 0 else
                                    round(now - self._goal_sent_at, 3)),
                "last_error": self._last_error,
                "result": dict(self._last_result) if self._last_result else None,
                "result_pending": self._result is not None,
                # >0 表示到点终态已到、正在完成宽限内等待动作 result。
                "result_grace_remaining_s": round(
                    max(0.0, self._result_grace_until - now), 3),
                "result_arrived": self._result_arrived,
                "linear_m_s": self._linear,
                "angular_rad_s": self._angular,
                "waiting": bool(self._goal_grace_until > now),
                "last_status": dict(self._last_status) if self._last_status else None,
            }
