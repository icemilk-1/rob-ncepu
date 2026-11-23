"""使能、解除与急停状态机协作者。

Phase 1 Step 4 从 ``HostNode`` 抽出。对外语义保持不变：

* ``arm`` / ``disarm`` / ``engage_estop`` / ``reset_estop`` 仍是 HostNode 同名
  公共方法；``_estop_recovery_lock`` / ``_estop_recovery_cancel`` 保留为属性；
* 急停路径的锁序不变：``_lock`` 内设置取消事件与 SafetyCore 锁存，释放后
  ``nav.cancel`` 与 ``stop_all``；``reset_estop`` 的 ``stop_all`` 同样在锁外；
* ``stop_all`` 仍留在 HostNode 作为跨协作者停车编排器，本协作者只调用它。

协作者不 import ``HostNode``，只使用注入 host 的 ``config`` / ``safety`` /
``nav`` / ``transport`` / ``_lock`` / ``_capability`` / ``_link_status`` /
``frame`` / ``_posture_cancel`` / ``stop_all`` / ``note_operator_activity`` /
``add_event`` / ``link_kind``。
"""

from __future__ import annotations

import math
import threading
import time


class SafetyGate:
    """使能/解除/急停/急停恢复。"""

    def __init__(self, host) -> None:
        self._host = host
        self.estop_recovery_lock = threading.Lock()
        self.estop_recovery_cancel = threading.Event()

    # ------------------------------------------------------------------ 使能
    def arm(self) -> tuple[bool, str]:
        host = self._host
        if host.safety.estop:
            return False, "急停锁存中，先复位急停"
        status = host._link_status()
        if not status.get("connected"):
            return False, "链路未连接，无法使能"
        if not host._capability("arm"):
            return False, "当前链路不支持使能；请使用「机载 ROS · SSH」或机载 ROS1"
        if host.safety.posture_active:
            return False, "姿态切换进行中，等待完成后再使能"
        with host._lock:
            frame = host.frame
        ready_basic = int(host.config.get("safety.ready_basic", 6))
        state_timeout = float(host.config.get("safety.state_timeout_s", 0.8))
        if frame is None or (time.monotonic() - frame.stamp) > state_timeout:
            return False, "没有新鲜状态反馈，无法使能"
        if int(frame.basic) != ready_basic:
            return False, f"机器人当前 basic={frame.basic}，请先站立到力控站立({ready_basic})"
        host.stop_all("使能前停车")
        host.note_operator_activity()
        host.add_event("info", "arm_request", "请求使能：切换到自动模式")
        timeout = float(host.config.get("posture.timeout_s", 20.0))
        try:
            ok, message = host.transport.arm(timeout_s=timeout)
        except Exception as error:
            ok, message = False, f"使能异常：{error}"
        host.add_event("info" if ok else "error", "arm", message)
        return ok, message

    def disarm(self) -> tuple[bool, str]:
        host = self._host
        if not host._capability("arm"):
            return True, "当前链路无自动模式，无需解除"
        host.stop_all("解除前停车")
        try:
            ok, message = host.transport.disarm()
        except Exception as error:
            ok, message = False, f"解除异常：{error}"
        host.add_event("info" if ok else "warn", "disarm", message)
        return ok, message

    # ------------------------------------------------------------------ 手动操控
    def teleop(self, linear: float, angular: float, deadman: bool) -> tuple[bool, str]:
        host = self._host
        if host.safety.estop:
            return False, "急停锁存中，先复位急停"
        if host.safety.posture_active:
            return False, "姿态切换进行中，禁止手动操控"
        host.note_operator_activity()
        host.safety.set_teleop(linear, angular, deadman)
        if deadman and (abs(linear) > 1e-6 or abs(angular) > 1e-6):
            if host.nav.state in ("following", "aligning"):
                host.nav.cancel("手动接管，导航取消")
                host.add_event("info", "nav_cancel", "手动接管，导航已取消")
            if host.exploration_state.get("state") == "active":
                host._exploration_goal = None
                host._set_exploration("paused", "手动接管，探索暂停", time.monotonic())
                host.add_event("warn", "exploration_paused",
                               "手动接管，自主探索已暂停（可点「继续探索」恢复）")
        return True, ""

    # ------------------------------------------------------------------ 急停
    def engage_estop(self, reason: str = "手动急停") -> tuple[bool, str]:
        host = self._host
        with host._lock:
            self.estop_recovery_cancel.set()
            host._posture_cancel.set()
            host.safety.engage_estop(reason)
        host.nav.cancel("急停触发，导航取消")
        host.stop_all("急停：零速")
        detail = ""
        if (host._capability("vendor_estop")
                and bool(host.config.get("safety.vendor_estop_on_estop", True))):
            try:
                ok, detail = host.transport.emergency_stop()
                if not ok:
                    detail = f"厂商急停未确认：{detail}"
            except Exception as error:
                detail = f"厂商急停发送异常：{error}"
        message = "急停已锁存，所有运动指令被拦截"
        if detail:
            message += f"；{detail}"
        host.add_event("error", "estop", f"急停已触发：{reason}｜{detail or '仅软件零速'}")
        return True, message

    def reset_estop(self, hold_s: float | None = None,
                    recover_protection: bool = False) -> tuple[bool, str]:
        host = self._host
        required = float(host.config.get("safety.estop_reset_hold_s", 1.2))
        try:
            held = float(hold_s)
        except (TypeError, ValueError):
            held = 0.0
        if not math.isfinite(held) or held < required:
            return False, f"急停复位需长按至少 {required:.1f} 秒"
        # A reloaded UI may have lost its local latch while the bridge retains it.
        # Onboard transport can clear the bridge latch, so do not short-circuit
        # just because the local SafetyCore latch is already clear.
        reset_transport_probe = getattr(host.transport, "reset_estop", None)
        if (not host.safety.estop and host.link_kind != "ssh_ros"
                and not callable(reset_transport_probe)):
            return True, "急停未锁存"
        if not self.estop_recovery_lock.acquire(False):
            return False, "急停恢复正在进行"
        try:
            with host._lock:
                self.estop_recovery_cancel.clear()
                if host.link_kind == "ssh_ros" and not host.safety.estop:
                    host.safety.engage_estop("机载急停恢复中")
                transport = host.transport
            host.stop_all("急停恢复前停车，取消旧任务")
            reset_transport = getattr(transport, "reset_estop", None)
            message = "急停已复位，需重新按住方向键才可运动"
            if host.link_kind == "ssh_ros" and not callable(reset_transport):
                return False, "当前链路缺少机载急停恢复接口，请更新后重试"
            if callable(reset_transport):
                try:
                    result = (reset_transport(recover_protection=recover_protection,
                                              cancel=self.estop_recovery_cancel)
                              if host.link_kind == "ssh_ros" else reset_transport())
                    if isinstance(result, tuple):
                        ok, message = result
                        if not ok:
                            host.add_event("error", "estop_reset_failed", message)
                            return False, message
                    elif host.link_kind == "ssh_ros":
                        return False, "缺少机载恢复确认，急停保持锁存"
                except Exception as error:
                    message = f"机载急停恢复失败，急停保持锁存。{error}"
                    host.add_event("error", "estop_reset_failed", message)
                    return False, message
            with host._lock:
                if (self.estop_recovery_cancel.is_set()
                        or host.transport is not transport):
                    return False, "恢复已被新的急停取消"
                host.safety.reset_estop()
            host.add_event("info", "estop_reset", message)
            return True, message
        finally:
            self.estop_recovery_lock.release()