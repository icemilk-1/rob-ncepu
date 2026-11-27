"""导航速度建议后端策略接口。

把「本地 Pure Pursuit 跟踪器」与「外部规划器（机载 TEB 建议通道）」从
``ControlNode`` / ``OnboardNode`` 的父子类私有钩子覆写网中抽离为显式协作者：

* ``LocalNavigationBackend``：上位机 mock / 遗留直连 / 机载 shadow_eval 使用；
* 机载 execute 模式的 TEB 建议后端位于 ``lite2_sim.onboard.teb_backend``，
  通过同一策略接口注入，保持单向依赖（``host_ui.app`` 不导入 ``lite2_sim.onboard``）。
"""
from __future__ import annotations

from typing import Protocol


class NavigationBackend(Protocol):
    """控制环每拍消费的速度建议来源契约。"""

    uses_external: bool

    def refresh_connection(self, host) -> None: ...

    def apply_suggestion(self, host, command) -> list[float] | None: ...

    def idle(self, host) -> None: ...


class LocalNavigationBackend:
    """本地路径跟踪建议后端（Host / Shadow 离线评估）。"""

    uses_external: bool = False

    def refresh_connection(self, host) -> None:  # noqa: ARG002 - 协议对齐
        return None

    @staticmethod
    def forward_to_safety(host, command) -> list[float] | None:
        if command is None:
            host.safety.clear_nav()
            return None
        suggestion = [float(command[0]), float(command[1])]
        host.safety.set_nav_command(*suggestion, True)
        return suggestion

    def apply_suggestion(self, host, command) -> list[float] | None:
        return self.forward_to_safety(host, command)

    def idle(self, host) -> None:
        host.safety.clear_nav()
