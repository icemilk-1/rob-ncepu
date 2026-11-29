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

import math
import time

from .types import wrap_deg

#: 探索规划进行中的哨兵（原先在 host_ui.app.node，随 tick 迁移）。
EXPLORATION_PLAN_PENDING = object()


class FrontierRetry:
    """Track retries for one frontier across successive map observations."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.goal = None
        self.started = 0.0
        self.attempts = 0
        self.stamp = None

    def observe_failure(self, goal, stamp, now, radius):
        """Return whether to retry and whether this is a new failure series."""
        first = self.goal is None or math.dist(goal, self.goal) > radius
        if first:
            self.goal = tuple(goal)
            self.started = now
            self.attempts = 1
            self.stamp = stamp
        elif stamp != self.stamp:
            self.attempts += 1
            self.stamp = stamp
        elapsed = now - self.started
        if elapsed >= 8.0 or (elapsed >= 5.0 and self.attempts >= 2):
            self.reset()
            return False, first
        return True, first


def plan_exploration(explorer, grid, pose, now, shared, nav_config, target=None):
    """Compute on a private snapshot without access to the execution bridge."""
    from navigation_core.exploration_adapters import from_host_grid

    from .nav import PlanResult, PointNavigator

    if target is None:
        decision = explorer.step(grid, pose, now) if shared else explorer.next_goal(
            grid, pose if nav_config["exploration_controller"] == "sim_ported" else pose[:2], now)
        goal = decision.get("goal") if shared else decision
        preview = explorer.frontiers_preview(grid, 200)
    else:
        decision = goal = target
        preview = None
    if target is None and shared and decision.get("reason") == "coverage_sweep":
        return explorer, decision, preview, PlanResult(True, decision["path"], "往复覆盖路径")
    coverage = getattr(getattr(explorer, "core", None), "coverage", None)
    if target is not None and coverage is not None:
        sweep_path = coverage.retry_path(from_host_grid(grid), pose, target, nav_config["inflate_m"])
        if sweep_path is not None:
            result = PlanResult(bool(sweep_path), sweep_path, "往复覆盖路径" if sweep_path else "覆盖条带受阻")
            return explorer, decision, preview, result
    navigator = PointNavigator(dict(nav_config, exploration_controller="legacy"), {})
    navigator.diagnose_start = True
    path = navigator.plan_goal(*goal[:2], grid, pose) if goal is not None else None
    return explorer, decision, preview, path


def _bearing_label(degrees: float) -> str:
    """Human label for a body-relative bearing (0° ahead, positive = left)."""
    value = float(degrees)
    if abs(value) <= 22.5:
        return "前方"
    if abs(value) <= 67.5:
        return "左前" if value > 0 else "右前"
    if abs(value) <= 112.5:
        return "左侧" if value > 0 else "右侧"
    if abs(value) <= 157.5:
        return "左后" if value > 0 else "右后"
    return "后方"

# 三个探索候选的具体算法画像（UI/文档"标明用了什么算法"的单一事实源）。
ALGORITHM_DETAIL = {
    "host_baseline": {
        "label": "探索基线",
        "frontier": "8邻域前沿聚簇 + 质心回退",
        "search": "Dijkstra 可达代价",
        "score": "距离 − 0.5·√gain",
        "planner": "八方向 A*（欧氏膨胀、禁切角）",
        "tracker": "TEB（机载执行）",
    },
    "unified_frontier_v1": {
        "label": "统一前沿 v1",
        "frontier": "前沿聚簇 + 0.5 m 有界回退",
        "search": "Dijkstra 可达代价（全候选一次）",
        "score": "距离 − 0.5·√gain + 风险",
        "planner": "共享 A*（起点气泡/未知区语义贯通）",
        "tracker": "TEB（机载执行）",
    },
    "sim_ported": {
        "label": "仿真移植",
        "frontier": "plan_grid 可恢复前沿视点（单格评分）",
        "search": "原生 Dijkstra 代价",
        "score": "path + 3·visits + 后向惩罚",
        "planner": "原生 A*（严格目标，无落点吸附）",
        "tracker": "TEB（机载执行）",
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

    def _seek_new_view(self, now, pose):
        probe = getattr(self._host, "_start_exploration_probe", None)
        return bool(probe and probe(now, pose))

    def _goal_failure_evidence(self):
        """只读诊断：探索目标失败事件附带的膨胀半径/来源与地图身份。

        ``nav.last_goal_diagnosis`` 由共享规划在目标被拒时生成（含
        ``inflation_radius_m``、``inflation_sources``、地图 hash/identity），
        这里只透传并补上当时的 inflate_m / allow_unknown / map_revision；
        不参与任何门禁、选点或停车决定。
        """
        host = self._host
        diagnosis = getattr(host.nav, "last_goal_diagnosis", None)
        return dict(
            goal_diagnosis=(dict(diagnosis) if isinstance(diagnosis, dict) else None),
            inflate_m=float(host.config.get("nav.inflate_m", 0.45)),
            allow_unknown=bool(host.config.get("nav.allow_unknown", False)),
            map_revision=getattr(host, "map_revision", None))

    def retry_blocked_frontier(self, now, pose, status):
        host = self._host
        goal = host._exploration_goal
        grid = host.map
        if (goal is None or grid is None or pose is None or
                host.nav.state != "blocked" or not host._navigation_map_ready(status)):
            return False
        pending = host._pending_plan
        retry_pending = pending is not None and pending[2] == ("retry", tuple(goal))
        if not retry_pending and now < host._exploration_retry_at:
            return True
        # The first invalid path stops immediately, then the same goal is
        # replanned on a current snapshot while the robot waits at zero.
        if not retry_pending and not host._defer_frontier_failure(goal, now):
            host.explorer.blacklist(*goal, "repeated_blocked", now)
            host._exploration_goal = None
            host.exploration_state["message"] = "多次重规划仍受阻，暂避此前沿"
            host._exploration_retry_at = now + 1.0
            self._seek_new_view(now, pose)
            return True
        target = host._exploration_plan(grid, pose, now, target=goal, purpose="retry")
        if target is not EXPLORATION_PLAN_PENDING:
            core = getattr(host.explorer, "core", None)
            yaw_rad = core.goal_yaw_rad if core is not None and core.goal == goal else None
            yaw_deg = (math.degrees(yaw_rad) if yaw_rad is not None
                       else getattr(host, "_exploration_goal_yaw_deg", None))
            accepted, _ = host._submit_exploration_goal(target, pose, yaw_deg)
            if accepted:
                host.exploration_state["message"] = "已更新前沿路径，继续探索"
            elif self._seek_new_view(now, pose):
                host._exploration_goal = None
                host._exploration_goal_yaw_deg = None
        return True

    def set_state(self, state: str, message: str, now: float | None = None) -> None:
        host = self._host
        with host._lock:
            self.state.update(
                state=state, message=str(message),
                since=time.monotonic() if now is None else float(now))
            if state in ("idle", "completed", "failed", "cancelled"):
                host._exploration_goal = None
                host._exploration_goal_yaw_deg = None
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
        if host.runtime_location == "onboard" and host.motion_output_enabled:
            payload["algorithm_detail"]["tracker"] = "TEB"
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

    def _exploration_tick(self, now: float, pose: tuple[float, float, float] | None,
                          link_up: bool, status: dict) -> None:
        """探索状态机：安全检查 -> 目标结果处理 -> 选下一个前沿目标。"""
        host = self._host
        state = self.state.get("state")
        if state not in ("active", "paused", "waiting_for_map_clearance"):
            return
        reason = ""
        transient = ""
        if host.safety.estop:
            reason = "急停锁存，探索已取消"
        elif host.safety.posture_active:
            reason = "姿态切换，探索已取消"
        elif not link_up:
            reason = "链路断开，探索已取消"
        elif pose is None:
            transient = "地图定位失效"
        elif host._operator_stale(now):
            reason = "操作者心跳超时，探索已取消"
        elif host._mapping_unavailable(status):
            reason = "建图已停止且定位无效，探索已取消"
        elif not host._navigation_map_ready(status):
            transient = "实时地图过期"
        if not reason and transient:
            # A single stale pose/map sample must not kill the mission: stop
            # motion at once, but keep the exploration through a short grace
            # window and only cancel if the fault persists.
            if host._exploration_fault_since is None:
                host._exploration_fault_since = now
                host.add_event("warn", "exploration_transient_fault",
                               transient + "（短暂，等待恢复）",
                               link_connected=status.get("connected"),
                               state_age_s=status.get("last_frame_age_s"),
                               localization=dict(status.get("localization") or {}),
                               map_health=dict(status.get("map_health") or {}))
            if now - host._exploration_fault_since < 1.0:
                host.nav.cancel(transient + "，导航暂停等待恢复")
                host.safety.clear_nav()
                self.state["message"] = transient + "，等待恢复"
                return
            reason = transient + "，探索已取消"
        elif not reason and host._exploration_fault_since is not None:
            host._exploration_fault_since = None
            host.add_event("info", "exploration_fault_recovered", "定位或地图输入恢复，探索继续")
        if reason:
            host._exploration_fault_since = None
            host.nav.cancel(reason)
            host.safety.clear_nav()
            host._set_exploration("cancelled", reason, now)
            host._exploration_preview = []
            host.add_event("warn", "exploration_cancel", reason,
                           link_connected=status.get("connected"),
                           state_age_s=status.get("last_frame_age_s"),
                           ssh_connected=status.get("ssh_connected"),
                           localization=dict(status.get("localization") or {}),
                           map_health=dict(status.get("map_health") or {}))
            return

        if state not in ("active", "waiting_for_map_clearance"):
            host._refresh_exploration_preview(now)
            return

        threshold = float(host.config.get("safety.joystick_threshold", 0.03))
        if host.frame is not None and host.frame.joystick_active(threshold):
            host.nav.cancel("物理遥控接管，探索暂停")
            host.safety.clear_nav()
            host._set_exploration("paused", "物理遥控接管，探索暂停；需手动继续", now)
            host.add_event("warn", "exploration_paused", "物理遥控接管，探索暂停")
            return

        if hasattr(host.explorer, "core"):
            host._shared_frontier_tick(now, pose)
            return

        pose_xy = (float(pose[0]), float(pose[1]))
        nav_state = host.nav.state
        goal = host._exploration_goal
        max_failures = int(host.config.get("explore.max_consecutive_failures", 3))

        if goal is not None and nav_state == "arrived":
            with host._lock:
                reached_map = host.map
            if reached_map is not None:
                host.explorer.mark_visited(goal[0], goal[1], reached_map)
            previous = host._exploration_last_arrival_pose
            min_progress = max(0.1, float(host.config.get("nav.tolerance_m", 0.15)))
            progressed = previous is None or math.dist(previous, pose_xy) >= min_progress
            with host._lock:
                if progressed:
                    self.state["goals_visited"] += 1
                visited = self.state["goals_visited"]
            if progressed:
                host._exploration_last_arrival_pose = pose_xy
                host._exploration_no_progress_arrivals = 0
            else:
                host._exploration_no_progress_arrivals += 1
            host._exploration_goal = None
            host._exploration_failures = 0
            host._exploration_observe_until = now + float(
                host.config.get("explore.observation_wait_s", 3.0))
            host._exploration_wait_started = None
            with host._lock:
                self.state["consecutive_failures"] = 0
            host.add_event("info", "exploration_goal",
                           f"探索目标已到达（第 {visited} 个）")
            if host._exploration_no_progress_arrivals >= 2:
                host.nav.cancel("连续前沿目标未产生实际位移")
                host.safety.clear_nav()
                host._exploration_retry_at = now + 3.0
                self.state["message"] = (
                    "连续前沿目标未产生实际位移；保持探索，等待新地图后重选")
                host.add_event("warn", "exploration_waiting",
                               self.state["message"])
                return
        elif goal is not None and nav_state in ("blocked", "stuck"):
            if host._defer_frontier_failure(goal, now):
                host._exploration_goal = None
                return
            host.explorer.blacklist(goal[0], goal[1], nav_state, now)
            host._exploration_goal = None
            host._exploration_failures += 1
            with host._lock:
                self.state["consecutive_failures"] = host._exploration_failures
                self.state["blacklisted"] = int(
                    host.explorer.stats().get("blacklisted") or 0)
            host.add_event("warn", "exploration_goal",
                           f"探索目标失败（{nav_state}），已拉黑该区域",
                           nav_state=nav_state, **self._goal_failure_evidence())
            if host._exploration_failures >= max_failures:
                message = (f"连续 {host._exploration_failures} 次探索目标失败；"
                           "保持探索，短暂等待后重选其他前沿")
                host._exploration_failures = 0
                host._exploration_retry_at = now + 5.0
                with host._lock:
                    self.state["consecutive_failures"] = 0
                self.state["message"] = message
                host.add_event("warn", "exploration_waiting", message,
                               **self._goal_failure_evidence())
        elif goal is not None and nav_state in ("cancelled", "idle"):
            # 目标被手动/安全原因取消，作废本次目标后重新选择
            host._exploration_goal = None

        if host._exploration_goal is None and host.nav.state not in ("following", "aligning"):
            if now < max(host._exploration_observe_until, host._exploration_retry_at):
                self.state["message"] = "已到达前沿，停车等待新观测"
                host._refresh_exploration_preview(now)
                return
            host._exploration_retry_at = now + 1.0
            with host._lock:
                grid = host.map
            if grid is None:
                host._set_exploration("failed", "地图不可用，探索中止", now)
                host.add_event("error", "exploration_failed", "地图不可用，探索中止")
                return
            try:
                target = host._exploration_plan(grid, pose, now)
                if target is EXPLORATION_PLAN_PENDING:
                    host._exploration_retry_at = now
                    return
            except Exception as error:  # 算法异常不能拖死控制环
                host._set_exploration("failed", f"前沿计算失败：{error}", now)
                host.add_event("error", "exploration_failed", f"前沿计算失败：{error}")
                return
            if target is None:
                stats = host.explorer.stats()
                why = stats.get("decision_reason", "no_candidates")
                signature = (host._map_session, grid.name, why)
                if host._exploration_wait_started is None or signature != host._exploration_wait_signature:
                    host._exploration_wait_started = now
                    host._exploration_wait_signature = signature
                elapsed = now - host._exploration_wait_started
                identity = (host._map_session, grid.name, grid.resolution, grid.origin[2])
                source_stamp = (getattr(grid, "source_stamp", None)
                                if host.link_kind == "ssh_ros" else host.map_revision)
                has_free_space = any(value < 50 for value in grid.data)
                open_edge = any(grid.is_free(x, y) for x, y in (
                    [(x, 0) for x in range(grid.width)]
                    + [(x, grid.height - 1) for x in range(grid.width)]
                    + [(0, y) for y in range(grid.height)]
                    + [(grid.width - 1, y) for y in range(grid.height)]))
                confirmed = (host._completion_evidence.observe(now, identity, source_stamp)
                             if why == "no_frontiers" and has_free_space and not open_edge else False)
                if why != "no_frontiers" or not has_free_space or open_edge:
                    host._completion_evidence.reset()
                if why == "no_frontiers" and confirmed and host.complete_exploration_on_map_closure:
                    message = "当前地图已无未知边界，探索完成"
                    host._set_exploration("completed", message, now)
                    host._exploration_preview = []
                    host.add_event("info", "exploration_complete", message)
                else:
                    messages = {
                        "start_blocked":
                            "机器人起点被占据或进入障碍膨胀区；停车等待地图清障",
                        "start_out_of_map":
                            "机器人定位在地图范围外；停车等待定位和地图更新",
                        "invalid_pose":
                            "定位无效；停车等待定位恢复",
                        "no_candidates":
                            "仍有未知边界，但当前没有安全候选；保持探索并等待地图更新",
                        "waiting_for_map":
                            "候选区域暂避中；保持探索并等待新地图或冷却结束",
                        "no_frontiers":
                            "当前无可达前沿；保持探索，继续确认地图边界",
                    }
                    message = messages.get(
                        why, "暂无可执行前沿；保持探索并等待地图更新")
                    planning_status = stats.get("planning_status")
                    if why == "start_blocked" and planning_status == "insufficient_observations":
                        message = "机器人起点尚未观测为空闲；停车等待地图更新"
                    elif why == "start_blocked" and planning_status == "start_out_of_map":
                        message = messages["start_out_of_map"]
                    if why not in ("start_blocked", "start_out_of_map", "invalid_pose"):
                        if self._seek_new_view(now, pose):
                            return
                    self.state["message"] = message
                    if host._exploration_wait_message != message:
                        host._exploration_wait_message = message
                        host.add_event("info", "exploration_waiting", message,
                                       reason=why, planning_status=planning_status,
                                       elapsed_s=round(elapsed, 1))
                return
            host._exploration_wait_started = None
            host._exploration_wait_signature = None
            host._exploration_wait_message = ""
            host._completion_evidence.reset()
            ok, message = host._submit_exploration_goal(target, pose)
            if ok:
                host._exploration_goal = (float(target[0]), float(target[1]))
                with host._lock:
                    self.state["last_goal"] = [round(target[0], 3),
                                                           round(target[1], 3)]
                host.add_event("info", "exploration_goal",
                               f"探索目标 ({target[0]:.2f}, {target[1]:.2f})：{message}")
            else:
                if self._seek_new_view(now, pose) or host._defer_frontier_failure(target, now):
                    return
                host.explorer.blacklist(target[0], target[1], "plan_failed", now)
                host._exploration_failures += 1
                with host._lock:
                    self.state["consecutive_failures"] = host._exploration_failures
                    self.state["blacklisted"] = int(
                        host.explorer.stats().get("blacklisted") or 0)
                if host._exploration_failures >= max_failures:
                    text = (f"连续 {host._exploration_failures} 次目标规划失败；"
                            f"保持探索并短暂等待：{message}")
                    host._exploration_failures = 0
                    host._exploration_retry_at = now + 5.0
                    with host._lock:
                        self.state["consecutive_failures"] = 0
                    self.state["message"] = text
                    host.add_event("warn", "exploration_waiting", text,
                                   **self._goal_failure_evidence())
        host._refresh_exploration_preview(now)

    def _shared_frontier_tick(self, now, pose):
        """Execution glue only; shared core owns selection and failure memory."""
        host = self._host
        if host._start_escape is not None:
            host._tick_start_escape(now, pose)
            return
        waiting_clearance = self.state.get("state") == "waiting_for_map_clearance"
        with host._lock:
            grid = host.map
            map_revision = host.map_revision
        max_attempts = int(host.config.get("explore.start_clearance_max_attempts", 5))
        if waiting_clearance:
            changed = map_revision != host._start_clearance_revision
            retry_exhausted = host._start_clearance_attempts >= max_attempts
            continuous = not host.complete_exploration_on_map_closure
            if ((not changed or retry_exhausted) and now < host._exploration_retry_at
                    or (retry_exhausted and not continuous)):
                if retry_exhausted and not continuous:
                    self.state["message"] = (
                        "起点清障重试达到上限；保持停止，等待人工继续或处置")
                host.safety.clear_nav()
                host._refresh_exploration_preview(now)
                return
            if changed:
                host._start_clearance_revision = map_revision
            host._start_clearance_attempts = min(max_attempts, host._start_clearance_attempts + 1)
            host._exploration_retry_at = now + float(
                host.config.get("explore.start_clearance_retry_s", 1.0))
        elif now < host._exploration_retry_at:
            return
        else:
            host._exploration_retry_at = now + 0.5
        event = None
        if host._exploration_goal is not None:
            if host.nav.state == "arrived":
                event = "arrived"
                self.state["goals_visited"] += 1
                host._exploration_goal = None
                host._exploration_observe_until = now + float(host.config.get("explore.observation_wait_s", 3.0))
            elif host.nav.state in ("blocked", "stuck"):
                goal, host._exploration_goal = host._exploration_goal, None
                if host._defer_frontier_failure(goal, now):
                    return
                event = "failed" if host.nav.state == "blocked" else "stalled"
        if event is not None:
            # Consume transition once, before a stationary observation dwell.
            host.explorer.core.suppress(host.explorer.core.goal,
                "visited" if event == "arrived" else event, now, failed=event != "arrived")
            if event == "arrived":
                host.explorer.core.failures = 0
        if now < host._exploration_observe_until:
            self.state["message"] = "已到达前沿，停车等待新观测"
            return
        if (host._exploration_goal is not None and
                host.nav.state in ("following", "aligning")):
            # Finish the accepted route before selecting another frontier.
            # PointNavigator still checks updated map geometry every tick and
            # reports blocked/stuck, which triggers the failure branch above.
            return
        decision = host._exploration_plan(grid, pose, now, shared=True)
        if decision is EXPLORATION_PLAN_PENDING:
            host._exploration_retry_at = now
            return
        self.state.update(frontiers=int(decision.get("raw_frontiers", 0)),
                                      blacklisted=decision.get("suppressed", 0),
                                      shared_core=decision)
        target = decision.get("goal")
        if target is None:
            host.nav.cancel("共享探索：" + decision["reason"])
            host.safety.clear_nav()
            host._exploration_goal = None
            self.state["message"] = "共享探索：" + decision["reason"]
            if decision["status"] == "map_complete":
                if host.complete_exploration_on_map_closure:
                    host._set_exploration("completed", "共享探索：闭合已知地图经多次新地图确认")
                else:
                    host._set_exploration("active", "当前地图暂无可达前沿，停车等待新观测", now)
                    host._exploration_retry_at = now + 3.0
                    self._seek_new_view(now, pose)
                return
            if decision["status"] == "start_blocked":
                host.nav.cancel("起点安全检查失败，等待地图清障")
                host.safety.clear_nav()
                host._start_clearance_revision = map_revision
                host._start_clearance_attempts = max(1, host._start_clearance_attempts)
                retry_s = float(host.config.get("explore.start_clearance_retry_s", 1.0))
                if (not host.complete_exploration_on_map_closure
                        and host._start_clearance_attempts >= max_attempts):
                    retry_s = max(retry_s, 3.)
                host._exploration_retry_at = now + retry_s
                escape = decision.get("start_escape") or {}
                diagnosis = decision.get("start_diagnosis") or {}
                sources = diagnosis.get("inflation_sources") or {}
                source_details = []
                for kind, label in (("occupied", "最近占用格"), ("unknown", "最近未知格")):
                    source = sources.get(kind)
                    if source is None:
                        continue
                    distance = source["grid_center_distance_m"]
                    description = "%s距起点格中心 %.2f m" % (label, distance)
                    if distance > 0:
                        x, y = source["center"]
                        bearing = math.degrees(math.atan2(y - pose[1], x - pose[0]))
                        description += "（机体方位 %+.0f°）" % wrap_deg(bearing - pose[2])
                    source_details.append(description)
                detail = "共享探索起点受阻（膨胀半径 %.2f m" % host.explorer.core.cfg["inflate_m"]
                if source_details:
                    detail += "，" + "、".join(source_details)
                detail += "），保持停止并等待地图证据"
                if escape:
                    detail += "。附近未膨胀格在机体方位 %+.0f°、%.1f m 处" % (
                        float(escape.get("relative_deg", 0.0)),
                        float(escape.get("distance_m", 0.0)))
                if waiting_clearance:
                    self.state["message"] = detail
                else:
                    host._set_exploration("waiting_for_map_clearance", detail, now)
                    host.add_event("warn", "shared_frontier_start_blocked", detail,
                                   diagnosis=diagnosis, start_escape=escape)
                    host._maybe_start_escape(now, pose, escape)
                if host._start_escape is None:
                    self._seek_new_view(now, pose)
            elif waiting_clearance:
                host._set_exploration("active", "起点已通过安全检查，继续等待可达前沿", now)
                host._start_clearance_attempts = 0
                host._start_clearance_revision = None
                self._seek_new_view(now, pose)
            elif self._seek_new_view(now, pose):
                return
            elif decision["reason"] == "no_reachable_frontier":
                self.state["message"] = "暂无可达前沿，前后移动观测尚未启动，等待重试"
            return
        if waiting_clearance:
            host._set_exploration("active", "地图清障已确认，恢复安全目标规划", now)
            host.add_event("info", "exploration_clearance_recovered",
                           "起点完整安全膨胀区已通过检查，恢复规划",
                           map_revision=map_revision,
                           attempts=host._start_clearance_attempts)
            host._start_clearance_attempts = 0
            host._start_clearance_revision = None
        selected = tuple(target)
        if selected != host._exploration_goal or host.nav.state not in ("following", "aligning"):
            if host._exploration_goal is not None:
                host.nav.cancel("共享核心切换目标")
                host.safety.clear_nav()
            yaw_rad = decision.get("goal_yaw_rad")
            yaw_deg = math.degrees(yaw_rad) if yaw_rad is not None else None
            ok, message = host._submit_exploration_goal(target, pose, yaw_deg)
            if ok:
                host._exploration_goal = selected
                host._exploration_goal_yaw_deg = yaw_deg
                self.state["message"] = "共享核心探索目标已规划"
            else:
                host._exploration_goal = None
                host._exploration_goal_yaw_deg = None
                if self._seek_new_view(now, pose):
                    return
                host.add_event(
                    "warn", "shared_frontier_goal_failed",
                    "共享核心探索目标下发失败：%s" % message,
                    goal=[round(float(selected[0]), 3), round(float(selected[1]), 3)],
                    reason=str(message), **self._goal_failure_evidence())
                if not host._defer_frontier_failure(selected, now):
                    host.explorer.core.suppress(selected, message, now)

    def _maybe_start_escape(self, now, pose, escape):
        """Drive autonomously to the nearest clear cell when the start is blocked.

        Safety-gated and bounded: onboard execute mode only, explicitly enabled,
        START running, operator present, no e-stop/posture, short straight move
        on the raw obstacle mask, at most three attempts.
        """
        host = self._host
        if not bool(host.config.get("explore.start_escape_autonomy", False)):
            return
        if getattr(host, "runtime_location", "host") != "onboard":
            return
        if not getattr(host, "motion_output_enabled", False):
            return
        if host._start_escape is not None or pose is None or not escape:
            return
        if host._start_escape_attempts >= 3:
            if host._start_escape_attempts == 3:
                host._start_escape_attempts += 1
                host.add_event("warn", "start_escape_giveup",
                               "自主挪车已尝试 3 次仍无法开始探索；请手动遥控到空旷区域")
            return
        distance = float(escape.get("distance_m") or 0.0)
        if not 0.12 <= distance <= 1.5:
            return
        if host.safety.estop or host.safety.posture_active or host._operator_stale(now):
            return
        ledger = getattr(host, "ledger", None)
        if ledger is not None:
            task = ledger.task()
            if not task or task["kind"] != "START" or task["state"] != "running":
                return
        with host._lock:
            grid = host.map
        x, y = float(escape["x"]), float(escape["y"])
        accepted = host.nav.set_escape_goal(x, y, grid, pose, now)
        ok, message = host._finish_goal_submission(x, y, None, accepted)
        if not ok:
            host.add_event("warn", "start_escape_failed",
                           "自主挪车目标未获准：" + str(message))
            return
        host._start_escape = dict(target=(float(escape["x"]), float(escape["y"])),
                                  started=now, distance_m=distance)
        self.state["message"] = "起点受阻，自主挪向最近可行区（%.1f m）" % distance
        host.add_event("info", "start_escape_begin",
                       "起点受阻，自主挪向最近可行区：机体方位 %+.0f°（%s）、%.1f m" % (
                           float(escape.get("relative_deg", 0.0)),
                           _bearing_label(escape.get("relative_deg", 0.0)), distance),
                       target=list(host._start_escape["target"]))

    def _tick_start_escape(self, now, pose):
        host = self._host
        escape = host._start_escape
        if (host.safety.estop or host.safety.posture_active or pose is None
                or host._operator_stale(now)):
            host.nav.cancel("自主挪车中止")
            host.safety.clear_nav()
            host._start_escape = None
            host.add_event("warn", "start_escape_aborted",
                           "自主挪车中止：安全前提不满足，请手动遥控")
            return
        if now - float(escape.get("started") or now) > 15.0:
            host.nav.cancel("自主挪车超时")
            host.safety.clear_nav()
            host._start_escape = None
            host.add_event("warn", "start_escape_failed", "自主挪车超时，请手动遥控挪车")
            return
        state = host.nav.state
        if state == "arrived":
            host._start_escape = None
            host._start_escape_attempts += 1
            host._start_clearance_revision = None
            host._exploration_retry_at = 0.0
            self.state["message"] = "已自主挪到最近可行区，重新核验起点"
            host.add_event("info", "start_escape_arrived", "已自主挪到最近可行区，重新核验起点")
        elif state in ("blocked", "stuck", "failed", "cancelled"):
            host._start_escape = None
            host.add_event("warn", "start_escape_failed",
                           "自主挪车未完成（%s），请手动遥控挪车" % state)
