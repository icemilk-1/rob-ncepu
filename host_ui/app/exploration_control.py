"""探索状态容器：对外状态字典与状态切换入口。

Phase 1 Step 7a 从 ``HostNode`` 抽出（7b 再迁移 tick 编排）。约束：

* ``exploration_state`` 保持同键、同“锁外可写”语义，并在 HostNode 上保留
  可读写 property，外部（server/runtime/测试）直接读写不变；
* ``_set_exploration`` 是 Onboard 覆盖并显式调用 ``super()`` 的方法，HostNode
  保留同名薄委托；
* 不新增锁；状态切换沿用原来的 ``_lock`` 临界区；
* 其余探索字段（goal/preview/retry/escape 等）仍在 HostNode，7b 再迁。
"""

from __future__ import annotations

import time

# 三个探索候选的具体算法画像（UI/文档"标明用了什么算法"的单一事实源）。
ALGORITHM_DETAIL = {
    "host_baseline": {
        "label": "探索基线",
        "frontier": "8邻域前沿聚簇 + 质心回退",
        "search": "Dijkstra 可达代价",
        "score": "距离 − 0.5·√gain",
        "planner": "八方向 A*（欧氏膨胀、禁切角）",
        "tracker": "pure_pursuit 纯跟踪",
    },
    "unified_frontier_v1": {
        "label": "统一前沿 v1",
        "frontier": "前沿聚簇 + 0.5 m 有界回退",
        "search": "Dijkstra 可达代价（全候选一次）",
        "score": "距离 − 0.5·√gain + 风险",
        "planner": "共享 A*（起点气泡/未知区语义贯通）",
        "tracker": "pure_pursuit 纯跟踪",
    },
    "sim_ported": {
        "label": "仿真移植",
        "frontier": "plan_grid 可恢复前沿视点（单格评分）",
        "search": "原生 Dijkstra 代价",
        "score": "path + 3·visits + 后向惩罚",
        "planner": "原生 A*（严格目标，无落点吸附）",
        "tracker": "pure_pursuit 纯跟踪",
    },
}


class ExplorationControl:
    """探索状态字典与状态切换。"""

    def __init__(self, host) -> None:
        self._host = host
        self.state: dict = {
            "state": "idle", "message": "", "since": time.monotonic(),
            "frontiers": 0, "goals_visited": 0, "blacklisted": 0,
            "consecutive_failures": 0, "last_goal": None,
        }

    def set_state(self, state: str, message: str, now: float | None = None) -> None:
        host = self._host
        with host._lock:
            self.state.update(
                state=state, message=str(message),
                since=time.monotonic() if now is None else float(now))
            if state in ("idle", "completed", "failed", "cancelled"):
                host._exploration_goal = None
                host._start_escape = None

    def snapshot(self) -> dict:
        host = self._host
        with host._lock:
            payload = dict(self.state)
            payload["frontiers_preview"] = [list(point) for point in host._exploration_preview]
        payload["since"] = round(payload.get("since") or 0.0, 3)
        payload["algorithm"] = (
            "sim_ported" if host.config.get("explore.exploration_controller") == "sim_ported"
            else "unified_frontier_v1" if hasattr(host.explorer, "core") else "host_baseline")
        payload["algorithm_detail"] = dict(ALGORITHM_DETAIL[payload["algorithm"]])
        if payload.get("last_goal"):
            payload["last_goal"] = [round(float(v), 3) for v in payload["last_goal"]]
        return payload

    # ------------------------------------------------------------------ 生命周期
    def start(self) -> tuple[bool, str]:
        """开始/继续自主探索：由前沿算法选目标，导航链路自动前往。"""
        host = self._host
        if not bool(host.config.get("explore.enabled", True)):
            return False, "配置已禁用自主探索"
        if host.safety.estop:
            return False, "急停锁存中，无法开始探索"
        if host.safety.posture_active or host.posture_state.get("state") == "pending":
            return False, "姿态切换进行中，等待完成后再探索"
        if not host.link_up():
            return False, "链路未连接，无法开始探索"
        with host._lock:
            grid = host.map
        if grid is None:
            return False, "没有地图，无法探索；请先启动建图"
        status = host._link_status()
        if host._mapping_unavailable(status):
            return False, "建图未运行且定位无效，请先启动建图"
        if not host._navigation_map_ready(status):
            return False, "实时地图缺失或过期，请等待建图更新"
        pose = host.map_pose()
        if pose is None:
            return False, "地图定位不可用或过期，请先启动建图并等待定位"
        execution = host._execution_summary(status)
        if execution.get("armed") is not True or execution.get("mode_confirmed") is not True:
            return False, "未使能（自动模式），请先站立并点击「使能」"
        state = self.state.get("state")
        resume = state == "paused"
        if not resume:
            host.explorer.reset()
            host._exploration_failures = 0
            with host._lock:
                self.state.update(
                    goals_visited=0, blacklisted=0, consecutive_failures=0,
                    last_goal=None, frontiers=0)
            host._exploration_preview = []
            host._exploration_last_arrival_pose = None
            host._exploration_no_progress_arrivals = 0
        host._exploration_goal = None
        host._exploration_retry_at = 0.0
        host._exploration_observe_until = 0.0
        host._exploration_fault_since = None
        host._exploration_wait_started = None
        host._exploration_wait_signature = None
        host._start_clearance_revision = None
        host._start_clearance_attempts = 0
        host._start_escape = None
        host._start_escape_attempts = 0
        host._completion_evidence.reset()
        host._set_exploration("active", "继续探索中" if resume else "探索中")
        host.note_operator_activity()
        host.add_event("info", "exploration_start",
                       "继续自主探索" if resume else "开始自主探索建图")
        return True, "继续探索" if resume else "已开始自主探索"

    def stop(self, reason: str = "操作者停止探索") -> tuple[bool, str]:
        host = self._host
        state = self.state.get("state")
        if state not in ("active", "paused", "waiting_for_map_clearance"):
            return True, "当前没有进行中的探索"
        host.nav.cancel(reason)
        host.safety.clear_nav()
        host._set_exploration("cancelled", reason)
        host._exploration_preview = []
        host.add_event("warn", "exploration_cancel", reason)
        return True, reason

    def emit_error(self, message: str) -> None:
        """前沿计算异常限频上报（1 次 / 5 s）。"""
        host = self._host
        now = time.monotonic()
        if now - getattr(host, "_exploration_error_time", 0.0) < 5.0:
            return
        host._exploration_error_time = now
        host.add_event("warn", "exploration_error", message)

    def refresh_preview(self, now: float, force: bool = False) -> None:
        """前沿预览 1 Hz 刷新（避免每次 tick 都做全图扫描）。"""
        host = self._host
        if not force and now - host._exploration_preview_time < 1.0:
            return
        host._exploration_preview_time = now
        with host._lock:
            grid = host.map
        if grid is None:
            host._exploration_preview = []
            return
        try:
            host._exploration_preview = host.explorer.frontiers_preview(grid, 200)
            stats = host.explorer.stats()
        except Exception as error:  # 算法异常不能拖死控制环
            host._emit_exploration_error(f"前沿计算失败：{error}")
            return
        with host._lock:
            self.state["frontiers"] = int(stats.get("frontiers") or 0)
            self.state["blacklisted"] = int(stats.get("blacklisted") or 0)