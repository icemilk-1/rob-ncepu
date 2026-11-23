"""姿态切换协作者：状态机、取消事件与工作线程。

Phase 1 从 ``HostNode`` 抽出的第一个协作者，用来定型后续拆分模式：

* 协作者持有自己的状态与锁（``state`` / ``cancel_event`` / ``thread`` / ``lock``）；
* ``HostNode`` 保留同名公共方法与 property，调用点零改动；
* 协作者不 import ``HostNode``，只通过构造时注入的 host 访问一组窄接口
  （``config`` / ``safety`` / ``nav`` / ``transport`` / ``_lock`` / ``frame`` /
  ``_capability`` / ``_link_status`` / ``add_event`` / ``note_operator_activity`` /
  ``stop_all``）。

锁序约束（2026-11-22 死锁复盘）：``stop_all`` 必须在 ``_posture_lock`` 之外调用；
请求路径保持“锁内检查 → 锁外停车 → 锁内双检提交”，不得把停车放回临界区。
"""

from __future__ import annotations

import threading
import time


class PostureControl:
    """姿态切换状态机。线程模型与抽取前完全一致。"""

    def __init__(self, host) -> None:
        self._host = host
        self.state: dict = {"state": "idle", "action": None,
                            "message": "", "since": 0.0}
        self.cancel_event = threading.Event()
        self.thread: threading.Thread | None = None
        self.lock = threading.Lock()

    # ------------------------------------------------------------------ 请求
    def request(self, action: str) -> tuple[bool, str]:
        host = self._host
        if action not in ("stand", "lie"):
            return False, "姿态必须是 stand 或 lie"
        if host.safety.estop:
            return False, "急停锁存中，禁止姿态切换"
        if not host._capability("posture"):
            return False, "当前链路不支持姿态切换"
        if not host._link_status().get("connected"):
            return False, "链路未连接，无法切换姿态"
        with host._lock:
            frame = host.frame
        if frame is None or (time.monotonic() - frame.stamp) > \
                float(host.config.get("safety.state_timeout_s", 0.8)):
            return False, "没有新鲜状态反馈，无法切换姿态"
        if action == "stand" and int(frame.basic) != 1:
            return False, f"只有趴下状态 (basic=1) 才能起立，当前 basic={frame.basic}"
        if action == "lie" and int(frame.basic) != 6:
            return False, f"只有站立状态 (basic=6) 才能趴下，当前 basic={frame.basic}"
        with self.lock:
            if self.state.get("state") == "pending":
                return False, "已有姿态切换正在进行"
        # stop_all 在 OnboardNode 会取 _mission_lock；持有 _posture_lock 时调用
        # 会形成潜在 ABBA（Phase 1 把 snapshot 挪进 tick 后成环）。锁外停车，
        # 重新取锁后双检。
        host.stop_all("姿态切换前停车")
        with self.lock:
            if self.state.get("state") == "pending":
                return False, "已有姿态切换正在进行"
            host.nav.cancel("姿态切换，导航取消")
            host.safety.begin_posture(action)
            self.cancel_event.clear()
            self.state = {"state": "pending", "action": action,
                          "message": "正在切换，请勿操作", "since": time.monotonic()}
            host.note_operator_activity()
            self.thread = threading.Thread(
                target=self.run, args=(action,), daemon=True)
            self.thread.start()
        host.add_event("info", "posture_request",
                       f"请求{'起立' if action == 'stand' else '趴下'}，运动已锁定")
        return True, f"正在{'起立' if action == 'stand' else '趴下'}…"

    # ------------------------------------------------------------------ 执行
    def run(self, action: str) -> None:
        host = self._host
        timeout = float(host.config.get("posture.timeout_s", 20.0))
        try:
            ok, message = host.transport.set_posture(
                action, cancel=self.cancel_event, timeout_s=timeout)
        except Exception as error:
            ok, message = False, f"姿态切换异常：{error}"
        cancelled = self.cancel_event.is_set()
        host.safety.end_posture()
        with self.lock:
            if cancelled:
                self.state = {"state": "cancelled", "action": action,
                              "message": "姿态切换已取消", "since": time.monotonic()}
            elif ok:
                self.state = {"state": "ok", "action": action,
                              "message": message, "since": time.monotonic()}
            else:
                self.state = {"state": "failed", "action": action,
                              "message": message, "since": time.monotonic()}
        level = "info" if ok and not cancelled else ("warn" if cancelled else "error")
        host.add_event(level, "posture", message)

    # ------------------------------------------------------------------ 取消
    def cancel(self, reason: str = "操作者取消姿态切换") -> tuple[bool, str]:
        with self.lock:
            if self.state.get("state") != "pending":
                return True, "没有进行中的姿态切换"
            self.cancel_event.set()
            self.state["message"] = "已请求取消，等待机载姿态动作结束；运动保持锁定"
        self._host.add_event("warn", "posture_cancel", reason)
        return True, "已请求取消，等待机载动作结束"