"""机载 TEB 速度建议后端协作者。

封装机载 execute 模式下与 ``PlannerSuggestion`` 的连接维护、首帧等待诊断、
速度建议拉取和空闲取消，使 ``OnboardNode`` 通过组合策略驱动导航建议。
"""
from __future__ import annotations

from host_ui.app.navigation_backend import LocalNavigationBackend

#: 适配器到点终态（完成宽限的判据之一；CANCELLED 是主动取消，不算到点）。
TERMINAL_TEB_STATES = ("STATUS_SUCCEEDED", "STATUS_ABORTED", "STATUS_REJECTED",
                       "STATUS_PREEMPTED", "STATUS_RECALLED", "STATUS_LOST")
#: 适配器仍处于执行中（status_tick 与 action_active 的两种命名）。
RUNNING_TEB_STATES = ("ACTIVE", "STATUS_ACTIVE", "PENDING")


def result_grace_s(source) -> float:
    """Completion grace actually used by ``source`` (0=auto mirrors the client)."""
    grace = float(getattr(source, "result_grace_s", 0.0) or 0.0)
    if grace <= 0.0:
        stale = float(getattr(source, "stale_s", 0.3) or 0.3)
        grace = min(2.0, max(1.0, 3.0 * stale))
    return grace


def _count(value):
    """Positive int frame count; bools and non-numbers never qualify."""
    return (value if isinstance(value, int) and not isinstance(value, bool)
            and value > 0 else None)


class TebSuggestionBackend:
    """机载 execute 模式的唯一导航速度建议后端。"""

    uses_external: bool = True

    def refresh_connection(self, host) -> None:
        external_source = getattr(host, "external_source", None)
        if external_source is not None:
            # 静默看门狗只在 TEB 实际接管时计时，避免 idle 期重连风暴。
            external_source.set_active(host._external_active())
            # 任务被 stale 暂停后 poll() 不再执行；tick 主动重连（1 s 节流），
            # 保证适配器重启/僵尸接管后连接最终恢复。
            external_source.ensure_connected()

    def _stop_settle(self, host):
        """只读判定"到点后正常停发、动作 result 未到"（完成宽限）。

        只读 ``source.status()``，绝不调用 take_result / take_actionable_result
        ——破坏性读取只能在主 tick 的 ``_external_result_fault`` 里发生。
        命中返回 ``{state, cmd_frames, cmd_vel_age_s}``，否则 None。
        """
        source = getattr(host, "external_source", None)
        if source is None:
            return None
        try:
            status = source.status() or {}
        except Exception:  # noqa: BLE001 - 诊断读取失败按未命中处理
            return None
        adapter = status.get("last_status") or {}
        if status.get("result_pending"):
            return {"state": adapter.get("state"),
                    "cmd_frames": adapter.get("cmd_frames"),
                    "cmd_vel_age_s": adapter.get("cmd_vel_age_s")}
        grace = result_grace_s(source)
        state = adapter.get("state")
        frames = _count(adapter.get("cmd_frames"))
        cmd_age = adapter.get("cmd_vel_age_s")
        age = status.get("age_s")
        if (state in TERMINAL_TEB_STATES and frames is not None
                and isinstance(cmd_age, (int, float))
                and not isinstance(cmd_age, bool) and cmd_age <= grace):
            return {"state": state, "cmd_frames": frames,
                    "cmd_vel_age_s": cmd_age}
        if (state in RUNNING_TEB_STATES and frames is not None
                and isinstance(age, (int, float)) and not isinstance(age, bool)
                and age <= grace):
            return {"state": state, "cmd_frames": frames,
                    "cmd_vel_age_s": cmd_age}
        return None

    def apply_suggestion(self, host, command) -> list[float] | None:  # noqa: ARG002
        if host.nav.state not in ("following", "aligning"):
            host._idle_navigation()
            return None
        if not host._external_active() or host._planner_goal_id is None:
            host.safety.clear_nav()
            return None
        suggestion = host.external_source.poll()
        if suggestion is None:
            settle = self._stop_settle(host)
            if settle is not None:
                # 到点正常停发：回零等待动作 result，不置 stale、不暂停。
                host.safety.set_nav_command(0.0, 0.0, True)
                host._note_teb_completing(host._planner_goal_id, **settle)
                return None
            completing = getattr(host, "_teb_completing_goal_id", None)
            if completing is not None and completing == host._planner_goal_id:
                host.add_event(
                    "warn", "teb_completion_timeout",
                    "TEB 完成宽限到期仍未收到动作结果，按速度建议过期停车",
                    goal_id=completing)
                host._teb_completing_goal_id = None
            host._external_stale = True
            host._note_teb_waiting(None)
            host.safety.clear_nav()
            return None
        host._external_stale = False
        if suggestion.get("waiting"):
            host._note_teb_waiting(suggestion)
            host.safety.set_nav_command(0.0, 0.0, True)
            return None
        host._note_teb_waiting(None)
        return LocalNavigationBackend.forward_to_safety(
            host, (suggestion["linear"], suggestion["angular"])
        )

    def idle(self, host) -> None:
        if host.external_source is not None and host._planner_goal_id is not None:
            host._cancel_external_goal()
        host._external_stale = False
        host.safety.clear_nav()
