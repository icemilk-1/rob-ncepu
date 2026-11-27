"""机载 TEB 速度建议后端协作者。

封装机载 execute 模式下与 ``PlannerSuggestion`` 的连接维护、首帧等待诊断、
速度建议拉取和空闲取消，使 ``OnboardNode`` 通过组合策略驱动导航建议。
"""
from __future__ import annotations

from host_ui.app.navigation_backend import LocalNavigationBackend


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

    def apply_suggestion(self, host, command) -> list[float] | None:  # noqa: ARG002
        if host.nav.state not in ("following", "aligning"):
            host._idle_navigation()
            return None
        if not host._external_active() or host._planner_goal_id is None:
            host.safety.clear_nav()
            return None
        suggestion = host.external_source.poll()
        if suggestion is None:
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
