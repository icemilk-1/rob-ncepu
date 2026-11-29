"""操控权租约协作者：操作者 ID、接管时间与心跳。

Phase 1 Step 2 从 ``HostNode`` 抽出。保持以下对外语义不变：

* ``operator_id`` / ``operator_since`` / ``last_operator_activity`` 在 HostNode 上
  仍是可读写属性，``runtime.py`` 与 ``server.py`` 直接读写它们；
* ``clients`` 留在 HostNode（server 无锁直接写）；
* ``release()`` 的停车动作在 ``_lock`` 之外调用，保持锁序约束；
* ``stale()`` 只读配置与心跳，不引入新的锁。

协作者不 import ``HostNode``，只使用注入 host 的 ``_lock`` / ``add_event`` /
``stop_all`` / ``clients``。
"""

from __future__ import annotations

import time


class OperatorLease:
    """单操控者租约。所有方法可在任意线程调用。"""

    def __init__(self, host) -> None:
        self._host = host
        self.id: int | None = None
        self.since: float | None = None
        self.last_activity = 0.0

    # ------------------------------------------------------------------ 接管
    def acquire(self, client_id: int | None) -> None:
        host = self._host
        with host._lock:
            self.id = client_id
            self.since = time.monotonic() if client_id is not None else None
        if client_id is not None:
            self.last_activity = time.monotonic()
            host.add_event("info", "operator_claim",
                           f"客户端 {client_id} 取得操控权（接管需在界面确认）")

    # ------------------------------------------------------------------ 释放
    def release(self, client_id: int | None = None) -> tuple[bool, str]:
        host = self._host
        with host._lock:
            if self.id is None:
                return True, "当前没有操控者"
            if client_id is not None and self.id != client_id:
                return False, "不是当前操控者"
            previous = self.id
            self.id = None
            self.since = None
        # 只报告"操控者离开"：机载运行时会保留任务并在操控端恢复后自动续跑，
        # 上位机模式由 stop_all 追加"探索已取消"。避免现场日志误报任务结束。
        host.stop_all("操控者已离开")
        host.add_event("info", "operator_release", f"客户端 {previous} 释放操控权")
        return True, "操控权已释放"

    # ------------------------------------------------------------------ 观测
    def snapshot(self) -> dict:
        host = self._host
        with host._lock:
            lease_age = (time.monotonic() - self.last_activity
                         if self.last_activity else None)
            return {"id": self.id,
                    "since": self.since,
                    "clients": host.clients,
                    "lease_age_s": round(lease_age, 2) if lease_age is not None else None}

    def note_activity(self) -> None:
        self.last_activity = time.monotonic()

    def stale(self, now: float, required: bool, timeout: float) -> bool:
        if not required:
            return False
        if self.last_activity <= 0:
            return True
        return (now - self.last_activity) > timeout