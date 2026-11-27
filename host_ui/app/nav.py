"""基于占据栅格的点到点导航。

定位/避障完全依赖外部（仿真或实机 SLAM/定位），本模块只做：

1. 在占据栅格上做带障碍膨胀的 A*（8 邻域、防切角），再用视线检查简化路径；
2. 纯追踪（pure pursuit）跟踪路径，输出 ``(linear, angular)``；
3. 到位判定与终点朝向对齐。

地图更新后重新检查剩余路径，控制输出经过短时轨迹碰撞检查。
地图与定位需要外部模块提供，速度由 SafetyCore 统一限幅与急停拦截。
"""
from __future__ import annotations

import hashlib
import heapq
import math
import threading
import sys
from dataclasses import dataclass, field
from pathlib import Path
from .types import GridMap, clamp, wrap_deg
from .local_cost import LocalCostMap

_NAVIGATION_CORE = (Path(__file__).resolve().parents[2] / "lite2_sim" /
                   "controllers" / "sensor_capture")
if str(_NAVIGATION_CORE) not in sys.path:
    sys.path.insert(0, str(_NAVIGATION_CORE))
from navigation_core.pure_pursuit import (lookahead_target, tracking_command,
                                         final_heading_command, adaptive_lookahead_distance)


# --------------------------------------------------------------------------- 规划器
@dataclass
class PlanResult:
    ok: bool
    path: list[tuple[float, float]] = field(default_factory=list)
    reason: str = ""
    expanded: int = 0
    start_diagnosis: dict | None = None
    #: Effective endpoint when it differs from the requested goal (bounded goal
    #: tolerance). Callers must track this point, not the raw request.
    goal: tuple[float, float] | None = None
    goal_diagnosis: dict | None = None

    def as_dict(self) -> dict:
        return {
            "ok": self.ok,
            "reason": self.reason,
            "expanded": self.expanded,
            "points": len(self.path),
        }


def _squared_distances(values: list[float]) -> list[float]:
    """一维平方欧氏距离变换，计算 min_i(values[i] + (x-i)^2)。"""
    sites: list[int] = []
    boundaries: list[float] = []
    for index, value in enumerate(values):
        if math.isinf(value):
            continue
        boundary = -math.inf
        while sites:
            previous = sites[-1]
            boundary = ((value + index * index - values[previous] - previous * previous)
                        / (2 * (index - previous)))
            if boundary > boundaries[-1]:
                break
            sites.pop()
            boundaries.pop()
        if not sites:
            boundary = -math.inf
        sites.append(index)
        boundaries.append(boundary)
    if not sites:
        return [math.inf] * len(values)
    result = []
    site = 0
    for index in range(len(values)):
        while site + 1 < len(sites) and boundaries[site + 1] < index:
            site += 1
        source = sites[site]
        result.append(values[source] + (index - source) ** 2)
    return result


def _build_blocked(grid: GridMap, inflate_m: float,
                   allow_unknown: bool) -> tuple[bytes, int, int]:
    """按欧氏距离膨胀占用栅格；未知区域按配置参与膨胀（进程级共享缓存）。"""
    from navigation_core.exploration_grid import obstacle_bits, shared_inflation
    unknown_blocks = not allow_unknown
    blocked = shared_inflation(
        grid.width, grid.height, grid.resolution, max(0.0, float(inflate_m)),
        obstacle_bits(grid.data, unknown_blocks=unknown_blocks), unknown_blocks)
    return blocked, grid.width, grid.height


def _goal_snap_candidates(grid: GridMap, goal_xy: tuple[float, float],
                          blocked: bytes, snap_m: float,
                          limit: int = 8) -> list[tuple[float, float]]:
    """Known-free cells within ``snap_m`` of a refused goal, nearest first.

    A point the operator clicks is validated against the raw occupancy byte, but
    the shared planner refuses any cell inside the conservative footprint
    inflation of an occupied *or unknown* neighbour.  That rejects perfectly
    observed free cells next to a wall or next to the unobserved band that the
    live mapper always leaves around them.  Relocating the endpoint by at most
    the arrival tolerance keeps the route on the untouched strict mask and never
    clears, snaps to unknown space, or shrinks the inflation radius.  ``blocked``
    already covers every occupied and unknown cell, so a clear cell here is
    known free by construction.
    """
    resolution = float(grid.resolution)
    if snap_m <= 0.0 or resolution <= 0.0:
        return []
    reach = int(math.floor(snap_m / resolution + 1e-9))
    if reach < 1:
        return []
    gx, gy = grid.world_to_index(*goal_xy)
    found = []
    for dy in range(-reach, reach + 1):
        for dx in range(-reach, reach + 1):
            if (dx == 0 and dy == 0) or dx * dx + dy * dy > reach * reach:
                continue
            x, y = gx + dx, gy + dy
            if not grid.contains_cell(x, y) or blocked[y * grid.width + x]:
                continue
            point = grid.cell_center(x, y)
            found.append((math.dist(point, goal_xy), point))
    found.sort(key=lambda item: item[0])
    return [point for _, point in found[:max(0, int(limit))]]


def _line_of_sight(grid: GridMap, blocked: bytes,
                   a: tuple[float, float], b: tuple[float, float]) -> bool:
    """遍历线段穿过的栅格，包括端点和角点两侧，使用地图坐标变换。"""
    ax, ay = grid.world_to_cell(*a)
    bx, by = grid.world_to_cell(*b)
    gx, gy = math.floor(ax), math.floor(ay)
    end_x, end_y = math.floor(bx), math.floor(by)

    def open_cell(x, y):
        return grid.contains_cell(x, y) and not blocked[y * grid.width + x]

    if not open_cell(gx, gy) or not open_cell(end_x, end_y):
        return False
    dx, dy = bx - ax, by - ay
    step_x = 1 if dx > 0 else -1
    step_y = 1 if dy > 0 else -1
    delta_x = abs(1 / dx) if dx else math.inf
    delta_y = abs(1 / dy) if dy else math.inf
    next_x = ((gx + 1 - ax) if dx > 0 else (ax - gx)) * delta_x if dx else math.inf
    next_y = ((gy + 1 - ay) if dy > 0 else (ay - gy)) * delta_y if dy else math.inf
    while (gx, gy) != (end_x, end_y):
        if abs(next_x - next_y) < 1e-12:
            if not open_cell(gx + step_x, gy) or not open_cell(gx, gy + step_y):
                return False
            gx += step_x
            gy += step_y
            next_x += delta_x
            next_y += delta_y
        elif next_x < next_y:
            gx += step_x
            next_x += delta_x
        else:
            gy += step_y
            next_y += delta_y
        if not open_cell(gx, gy):
            return False
    return True


def plan_path(grid: GridMap | None, start_xy: tuple[float, float],
              goal_xy: tuple[float, float], inflate_m: float = 0.30,
              allow_unknown: bool = False, max_expand: int = 300000,
              self_clear_m: float = 0.0, shared_core: bool = False,
              exploration_controller: str = "legacy", diagnose_start: bool = False,
              start_inflate_m: float = 0.0,
              start_exit_m: float | None = None,
              goal_snap_m: float | None = 0.30,
              allow_blocked_goal_snap: bool = False) -> PlanResult:
    """在栅格地图上规划路径，返回世界坐标点列（已平滑）。

    ``self_clear_m`` 仅为兼容旧调用保留，不改变障碍判断。疑似机身伪影
    必须在建图端用传感器证据处理，规划与跟踪使用同一份障碍语义。
    ``start_inflate_m`` 只作用于起点小气泡（机器人脚下），气泡外仍用
    ``inflate_m``；共享核心与 legacy 两条路径语义一致。
    ``goal_snap_m`` 是共享核心的落点容差：目标点本身是已知空闲、仅因附近
    障碍/未知膨胀被拒时，在不超过该半径的已知空闲格内重新规划（默认等同
    到达容差 0.30 m）。目标本身为障碍或未知格时不移位——除非显式开启
    ``allow_blocked_goal_snap``（现场操作员批准的有界重瞄：目标格被地图
    残留点遮挡时，允许把落点移动到半径内最近的已知空闲格，最终落点仍必须
    通过同一份 blocked 掩码）。``None`` 或 0 表示关闭。地图、未知语义与
    膨胀半径均不改变。
    """
    if grid is None:
        return PlanResult(False, reason="没有加载地图，无法规划")
    if not all(math.isfinite(value) for value in (*start_xy, *goal_xy)):
        return PlanResult(False, reason="起点或目标坐标无效")
    if exploration_controller == "sim_ported":
        from navigation_core.sim_frontier_port import plan_host_goal
        result = plan_host_goal(grid, start_xy, goal_xy, inflate_m)
        # A manual goal must remain the requested goal: a frontier fallback
        # is not a successful point-to-point route.
        return PlanResult(result.status == "path_found", result.path,
                          reason="sim_ported:" + result.status)
    if shared_core:
        from navigation_core.exploration_adapters import from_host_grid
        from navigation_core.exploration_grid import blocked_mask, plan_path as shared_plan
        canonical = from_host_grid(grid)
        result = shared_plan(canonical, start_xy, goal_xy, inflate_m,
                             diagnose_start=diagnose_start,
                             start_inflate_m=start_inflate_m,
                             start_exit_m=start_exit_m,
                             allow_unknown=allow_unknown)
        adjusted_goal = None
        if result["status"] == "goal_blocked":
            # Bounded goal tolerance: the strict shared mask still owns every
            # traversable cell; only the requested endpoint may move, by at most
            # the arrival tolerance, to a cell that mask already calls free.
            # A goal that is itself occupied or unobserved is never relocated:
            # the operator's pick has no observed free cell to honour.
            gx, gy = grid.world_to_index(*goal_xy)
            goal_known_free = grid.contains_cell(gx, gy) and grid.is_free(gx, gy)
            snap_m = 0.0 if goal_snap_m is None else float(goal_snap_m)
            snap_m = min(1.0, max(0.0, snap_m))
            if snap_m > 0.0 and (goal_known_free or allow_blocked_goal_snap):
                mask = blocked_mask(canonical, inflate_m, allow_unknown=allow_unknown)
                for candidate in _goal_snap_candidates(grid, goal_xy, mask, snap_m):
                    retry = shared_plan(canonical, start_xy, candidate, inflate_m,
                                        start_inflate_m=start_inflate_m,
                                        start_exit_m=start_exit_m,
                                        allow_unknown=allow_unknown)
                    if retry["status"] == "path_found":
                        result = retry
                        adjusted_goal = candidate
                        break
        diagnosis = result.get("start_diagnosis")
        if diagnosis is not None:
            diagnosis.update(map_data_sha256=hashlib.sha256(grid.data).hexdigest(),
                             map_source_stamp_s=grid.source_stamp,
                             inflation_radius_m=inflate_m, goal_xy=list(goal_xy))
        goal_diagnosis = result.get("goal_diagnosis")
        if goal_diagnosis is not None:
            goal_diagnosis.update(map_data_sha256=hashlib.sha256(grid.data).hexdigest(),
                                  map_source_stamp_s=grid.source_stamp,
                                  inflation_radius_m=inflate_m,
                                  requested_goal_xy=list(goal_xy))
        reason = "shared_core:" + result["status"]
        if adjusted_goal is not None:
            reason = "路径规划成功（目标点贴近障碍/未知膨胀区，已调整 %.2f m 至最近可通行格）" % (
                math.dist(adjusted_goal, goal_xy))
        elif result["status"] == "goal_blocked":
            reason += "（目标点位于障碍/未知膨胀区内，%.2f m 内无可通行落点）" % snap_m
        return PlanResult(result["status"] == "path_found", result["path"],
                          reason, start_diagnosis=diagnosis, goal=adjusted_goal,
                          goal_diagnosis=goal_diagnosis)
    blocked, width, height = _build_blocked(grid, inflate_m, allow_unknown)
    sgx, sgy = grid.world_to_index(*start_xy)
    if start_inflate_m:
        from navigation_core.exploration_adapters import from_host_grid
        from navigation_core.exploration_grid import start_bubble_mask
        blocked = start_bubble_mask(from_host_grid(grid), blocked, (sgx, sgy),
                                    start_inflate_m, inflate_m, start_exit_m,
                                    allow_unknown=allow_unknown)
    ggx, ggy = grid.world_to_index(*goal_xy)
    for label, gx, gy in (("起点", sgx, sgy), ("目标点", ggx, ggy)):
        if not grid.contains_cell(gx, gy):
            return PlanResult(False, reason=f"{label}超出地图范围")
        if blocked[gy * width + gx]:
            value = grid.at(gx, gy)
            if value >= 50:
                reason = f"{label}原始栅格被标为障碍"
            elif value < 0:
                reason = f"{label}原始栅格为未知，尚无自由空间观测"
            else:
                reason = f"{label}原始栅格自由，但被 {inflate_m:g} 米障碍或未知区膨胀覆盖"
            return PlanResult(False, reason=reason)
    start = (sgx, sgy)
    goal = (ggx, ggy)

    start_index = start[1] * width + start[0]
    goal_index = goal[1] * width + goal[0]
    if start_index == goal_index:
        return PlanResult(True, [(float(start_xy[0]), float(start_xy[1])),
                                 (float(goal_xy[0]), float(goal_xy[1]))],
                          reason="起点与目标点重合", expanded=1)

    size = width * height
    g_score = [float("inf")] * size
    came_from = [-1] * size
    closed = bytearray(size)
    g_score[start_index] = 0.0

    def heuristic(index: int) -> float:
        x, y = index % width, index // width
        dx, dy = abs(x - goal[0]), abs(y - goal[1])
        return (dx + dy) + (math.sqrt(2.0) - 2.0) * min(dx, dy)

    heap: list[tuple[float, int]] = [(heuristic(start_index), start_index)]
    steps = ((1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
             (1, 1, math.sqrt(2.0)), (1, -1, math.sqrt(2.0)),
             (-1, 1, math.sqrt(2.0)), (-1, -1, math.sqrt(2.0)))
    expanded = 0
    found = False
    while heap:
        _, current = heapq.heappop(heap)
        if closed[current]:
            continue
        closed[current] = 1
        expanded += 1
        if current == goal_index:
            found = True
            break
        if expanded > max_expand:
            return PlanResult(False, reason="规划搜索超限，请检查地图或减小膨胀半径",
                              expanded=expanded)
        cx, cy = current % width, current // width
        for dx, dy, cost in steps:
            nx, ny = cx + dx, cy + dy
            if nx < 0 or ny < 0 or nx >= width or ny >= height:
                continue
            neighbour = ny * width + nx
            if closed[neighbour] or blocked[neighbour]:
                continue
            # 防切角：斜向移动要求两个正交邻居都可通行
            if dx and dy and (blocked[cy * width + nx] or blocked[ny * width + cx]):
                continue
            tentative = g_score[current] + cost
            if tentative < g_score[neighbour]:
                g_score[neighbour] = tentative
                came_from[neighbour] = current
                heapq.heappush(heap, (tentative + heuristic(neighbour), neighbour))
    if not found:
        return PlanResult(False, reason="A* 未找到可行路径", expanded=expanded)

    # 回溯
    cells: list[int] = [goal_index]
    cursor = goal_index
    while cursor != start_index:
        cursor = came_from[cursor]
        if cursor < 0:
            return PlanResult(False, reason="路径回溯失败", expanded=expanded)
        cells.append(cursor)
    cells.reverse()

    raw = [(grid.cell_center(cell % width, cell // width)) for cell in cells]
    # 保留端点所在栅格的中心，保证真实端点与栅格路径的连接也经过视线校验。
    raw.insert(0, (float(start_xy[0]), float(start_xy[1])))
    raw.append((float(goal_xy[0]), float(goal_xy[1])))

    # 视线简化
    simplified: list[tuple[float, float]] = [raw[0]]
    index = 0
    while index < len(raw) - 1:
        nxt = index + 1
        candidate = nxt
        while candidate + 1 < len(raw) and _line_of_sight(
                grid, blocked, raw[index], raw[candidate + 1]):
            candidate += 1
        simplified.append(raw[candidate])
        index = candidate

    return PlanResult(True, simplified, reason="路径规划成功", expanded=expanded)


def _path_length(path: list[tuple[float, float]]) -> float:
    return sum(math.dist(a, b) for a, b in zip(path, path[1:]))


def _path_tracking_geometry(path: list[tuple[float, float]],
                            position: tuple[float, float]
                            ) -> tuple[float | None, float | None, float | None, int | None]:
    """Return signed cross-track error, tangent heading, arc position, and segment.

    Positive cross-track error means the robot is left of the path direction.
    This is diagnostic only; the controller's command law is unchanged.
    """
    if len(path) < 2:
        return None, None, None, None
    px, py = position
    best_distance_sq = math.inf
    result = (None, None, None, None)
    arc_start = 0.0
    for index, (start, end) in enumerate(zip(path, path[1:])):
        dx, dy = end[0] - start[0], end[1] - start[1]
        length_sq = dx * dx + dy * dy
        length = math.sqrt(length_sq)
        if length <= 1e-9:
            continue
        fraction = clamp(((px - start[0]) * dx + (py - start[1]) * dy)
                         / length_sq, 0.0, 1.0)
        projected_x = start[0] + fraction * dx
        projected_y = start[1] + fraction * dy
        error_x, error_y = px - projected_x, py - projected_y
        distance_sq = error_x * error_x + error_y * error_y
        if distance_sq < best_distance_sq:
            best_distance_sq = distance_sq
            signed_error = (dx * error_y - dy * error_x) / length
            result = (signed_error, math.atan2(dy, dx),
                      arc_start + fraction * length, index)
        arc_start += length
    return result


def _remaining_path(path: list[tuple[float, float]],
                    position: tuple[float, float]) -> list[tuple[float, float]]:
    """投影到最近的路径线段并裁剪已走部分。"""
    best_distance = math.inf
    best_index = 0
    projection = path[0]
    for index, (a, b) in enumerate(zip(path, path[1:])):
        dx, dy = b[0] - a[0], b[1] - a[1]
        length_squared = dx * dx + dy * dy
        fraction = 0.0
        if length_squared:
            fraction = clamp(((position[0] - a[0]) * dx + (position[1] - a[1]) * dy)
                             / length_squared, 0.0, 1.0)
        point = (a[0] + dx * fraction, a[1] + dy * fraction)
        distance = math.dist(position, point)
        if distance <= best_distance:
            best_distance = distance
            best_index = index
            projection = point
    return [projection, *path[best_index + 1:]]


def _point_along_path(path: list[tuple[float, float]], distance: float) -> tuple[float, float]:
    for a, b in zip(path, path[1:]):
        length = math.dist(a, b)
        if length >= distance and length > 0:
            fraction = distance / length
            return a[0] + (b[0] - a[0]) * fraction, a[1] + (b[1] - a[1]) * fraction
        distance -= length
    return path[-1]


# --------------------------------------------------------------------------- 跟踪器
@dataclass
class NavSnapshot:
    active: bool = False
    state: str = "idle"
    goal: list[float] | None = None
    path: list[list[float]] = field(default_factory=list)
    distance_m: float | None = None
    message: str = ""
    progress: float = 0.0
    planned_at: float = 0.0
    tracking: dict = field(default_factory=dict)

    def as_dict(self) -> dict:
        return {
            "active": self.active,
            "state": self.state,
            "goal": self.goal,
            "path": self.path,
            "distance_m": self.distance_m,
            "message": self.message,
            "progress": self.progress,
            "planned_at": self.planned_at,
            "tracking": dict(self.tracking),
        }


class PointNavigator:
    """点到点规划与（离线）路径跟踪。

    机载 execute 模式只使用本类的规划/吸附/栅格能力；``update`` 与局部
    绕障是 ``shadow_eval``、主机 mock 和回放工具的离线夹具，生产执行由
    TEB 承担（见 ``ControlNode._uses_external_navigation``）。
    """

    def __init__(self, nav_cfg: dict, limits: dict) -> None:
        self._lock = threading.RLock()
        self.nav = dict(nav_cfg)
        self.limits = dict(limits)
        self._state = "idle"
        self._goal: tuple[float, float, float | None] | None = None
        self._path: list[tuple[float, float]] = []
        self._distance: float | None = None
        self._message = ""
        self._planned_at = 0.0
        self._start_distance = 0.0
        self._last_progress_distance = float("inf")
        self._last_progress_time = 0.0
        self._last_heading_error = math.inf
        self._remaining_distance = 0.0
        self._grid: GridMap | None = None
        self._grid_signature = None
        self._blocked = b""
        self._motion_pose: tuple[float, float, float] | None = None
        self._motion_time = 0.0
        self._tracking: dict = {}
        self._shared_grid = None
        #: Straight-line escape from a blocked start: raw obstacle mask only.
        self._escape = False
        self._raw_signature = None
        self._raw_blocked = b""
        #: Start bubble: smaller self-inflation while still leaving the start.
        self._start_pose: tuple[float, float, float] | None = None
        self._start_inflate = 0.0
        self._start_exit = 0.0
        self._bubble_signature = None
        self._bubble_blocked = b""
        self.diagnose_start = False
        self.last_start_diagnosis = None
        self.last_goal_diagnosis = None
        # Real-time obstacle layer + short-trajectory detour selection.
        self._local_cost_enabled = bool(self.nav.get("local_cost_enabled", True))
        self.local_cost = LocalCostMap(
            resolution=float(self.nav.get("local_cost_resolution_m", .05)),
            inflation_m=float(self.nav.get("local_cost_inflation_m",
                                           self.nav.get("inflate_m", .30))),
            default_ttl_s=float(self.nav.get("local_cost_ttl_s", 6.0)),
            person_ttl_s=float(self.nav.get("person_ttl_s", 3.0)),
            min_height_m=float(self.nav.get("local_cost_min_height_m", .12)))
        self._blocked_since: float | None = None
        self._person_hold_until = 0.0

    # ------------------------------------------------------------------ 参数
    def update_config(self, nav_cfg: dict, limits: dict) -> None:
        with self._lock:
            self.nav = dict(nav_cfg)
            self.limits = dict(limits)

    # ------------------------------------------------------------------ 指令
    def set_goal(self, x: float, y: float, yaw_deg: float | None,
                 grid: GridMap | None, pose: tuple[float, float, float],
                 now: float) -> tuple[bool, str]:
        if not self.nav.get("enabled", True):
            self.last_start_diagnosis = None
            self.last_goal_diagnosis = None
            return False, "导航功能已在配置中禁用"
        result = self.plan_goal(x, y, grid, pose)
        # A bounded goal tolerance may move the endpoint into the same arrival
        # tolerance; track the point that was actually planned to, so arrival,
        # replanning and path visibility all reason about the same cell.
        goal_x, goal_y = result.goal or (x, y)
        return self.accept_goal(goal_x, goal_y, yaw_deg, grid, pose, now, result)

    def goal_snap_radius(self) -> float:
        value = self.nav.get("goal_snap_radius_m", self.nav.get("tolerance_m", 0.30))
        try:
            value = float(value)
        except (TypeError, ValueError):
            return 0.0
        return min(1.0, max(0.0, value)) if math.isfinite(value) else 0.0

    def plan_goal(self, x, y, grid, pose):
        nav = self.nav
        start_inflate = float(nav.get("start_inflate_m", 0.) or 0.)
        start_exit = float(nav.get("start_exit_m", 0.) or 0.)
        return plan_path(grid, (pose[0], pose[1]), (float(x), float(y)),
                           inflate_m=float(nav.get("inflate_m", 0.30)),
                           allow_unknown=bool(nav.get("allow_unknown", False)),
                           shared_core=bool(nav.get("shared_exploration_core_enabled", False)),
                           exploration_controller=nav.get("exploration_controller", "legacy"),
                           diagnose_start=self.diagnose_start,
                           start_inflate_m=start_inflate,
                           start_exit_m=start_exit or None,
                           goal_snap_m=self.goal_snap_radius(),
                           allow_blocked_goal_snap=bool(
                               nav.get("goal_snap_allow_blocked", False)))

    def accept_goal(self, x, y, yaw_deg, grid, pose, now, result, *, reselect_on_block=False):
        self.last_start_diagnosis = None
        self.last_goal_diagnosis = None
        if not self.nav.get("enabled", True):
            return False, "导航功能已在配置中禁用"
        start_inflate = float(self.nav.get("start_inflate_m", 0.) or 0.)
        start_exit = float(self.nav.get("start_exit_m", 0.) or 0.)
        self.last_start_diagnosis = result.start_diagnosis
        self.last_goal_diagnosis = result.goal_diagnosis
        if not result.ok:
            return False, result.reason
        with self._lock:
            self._reselect_on_block = reselect_on_block
            self._goal = (float(x), float(y), yaw_deg)
            self._start_pose = tuple(pose)
            self._start_inflate = start_inflate
            self._start_exit = start_exit or max(.5, 3. * start_inflate) if start_inflate else 0.
            self._path = result.path
            self._grid = grid
            self._state = "following"
            self._message = result.reason
            self._planned_at = now
            self._start_distance = _path_length(result.path)
            self._remaining_distance = self._start_distance
            self._distance = math.hypot(x - pose[0], y - pose[1])
            self._last_progress_distance = self._start_distance
            self._last_progress_time = now
            self._last_heading_error = math.inf
            self._motion_pose = tuple(pose)
            self._motion_time = now
            self._tracking = {}
            self._escape = False
        return True, f"已规划 {len(result.path)} 个路径点"

    def set_escape_goal(self, x: float, y: float, grid: GridMap | None,
                        pose: tuple[float, float, float],
                        now: float) -> tuple[bool, str]:
        """直行脱离受阻起点：不做 A* 起点膨胀检查，跟踪改用原始障碍掩膜。

        目标与直线由共享核心的 ``start_escape`` 选出，已在原始栅格上验证直线
        无遮挡；距离由调用方限制（≤1.5 m）。安全门禁、限速和任务授权不变。
        """
        if not self.nav.get("enabled", True):
            return False, "导航功能已在配置中禁用"
        if grid is None or pose is None:
            return False, "没有可用地图或定位"
        with self._lock:
            self._goal = (float(x), float(y), None)
            self._path = [(float(pose[0]), float(pose[1])), (float(x), float(y))]
            self._grid = grid
            self._state = "following"
            self._message = "起点脱离：直行至最近可行格"
            self._planned_at = now
            self._start_distance = _path_length(self._path)
            self._remaining_distance = self._start_distance
            self._distance = math.hypot(float(x) - pose[0], float(y) - pose[1])
            self._last_progress_distance = self._start_distance
            self._last_progress_time = now
            self._last_heading_error = math.inf
            self._motion_pose = tuple(pose)
            self._motion_time = now
            self._tracking = {}
            self._escape = True
            self._start_pose = tuple(pose)
            self._start_inflate = 0.0
            self._start_exit = 0.0
        return True, "已提交起点脱离目标"

    def cancel(self, message: str = "导航已取消") -> None:
        with self._lock:
            self._state = "cancelled" if self._state != "idle" else "idle"
            self._goal = None
            self._path = []
            self._distance = None
            self._message = message
            self._escape = False
            self._start_inflate = 0.0
            self._start_exit = 0.0

    def finish(self, state: str, message: str) -> None:
        with self._lock:
            self._state = state
            self._message = message
            self._distance = 0.0 if state == "arrived" else self._distance
            self._goal = None
            self._path = []
            self._escape = False
            self._start_inflate = 0.0
            self._start_exit = 0.0

    # ------------------------------------------------------------------ 跟踪
    def _blocked_for(self, grid: GridMap) -> bytes:
        common_geometry = (bool(self.nav.get("shared_exploration_core_enabled", False))
                           or self.nav.get("exploration_controller", "legacy") == "sim_ported")
        signature = (grid.width, grid.height, grid.resolution, grid.origin,
                     bytes(grid.data), float(self.nav.get("inflate_m", 0.30)),
                     bool(self.nav.get("allow_unknown", False)),
                     common_geometry,
                     self.nav.get("exploration_controller", "legacy"))
        if signature != self._grid_signature:
            if common_geometry:
                from navigation_core.exploration_adapters import from_host_grid
                from navigation_core.exploration_grid import blocked_mask
                self._shared_grid = from_host_grid(grid)
                self._blocked = blocked_mask(self._shared_grid, signature[5],
                                             allow_unknown=signature[6])
            else:
                self._shared_grid = None
                self._blocked, _, _ = _build_blocked(grid, signature[5], signature[6])
            self._grid_signature = signature
        return self._blocked

    def _visible(self, grid, blocked, a, b):
        if (self.nav.get("shared_exploration_core_enabled", False)
                or self.nav.get("exploration_controller", "legacy") == "sim_ported"):
            from navigation_core.exploration_grid import line_clear
            return line_clear(self._shared_grid, blocked, a, b)
        return _line_of_sight(grid, blocked, a, b)

    def _raw_blocked_for(self, grid: GridMap) -> bytes:
        """Obstacle-only (radius 0) mask used while leaving a blocked start."""
        common_geometry = (bool(self.nav.get("shared_exploration_core_enabled", False))
                           or self.nav.get("exploration_controller", "legacy") == "sim_ported")
        allow_unknown = bool(self.nav.get("allow_unknown", False))
        signature = (grid.width, grid.height, grid.resolution, grid.origin,
                     bytes(grid.data), common_geometry, allow_unknown)
        if signature != self._raw_signature:
            if common_geometry:
                from navigation_core.exploration_adapters import from_host_grid
                from navigation_core.exploration_grid import blocked_mask
                self._raw_blocked = blocked_mask(from_host_grid(grid), 0.0,
                                                 allow_unknown=allow_unknown)
            else:
                self._raw_blocked, _, _ = _build_blocked(grid, 0.0, allow_unknown)
            self._raw_signature = signature
        return self._raw_blocked

    def _start_bubbled(self, grid: GridMap, bubble: float) -> bytes:
        """Strict mask with the smaller self-inflation inside the start bubble."""
        if self._start_pose is None:
            return self._blocked_for(grid)
        radius = float(self.nav.get("inflate_m", .30))
        signature = (grid.width, grid.height, grid.resolution, grid.origin,
                     bytes(grid.data), radius, float(bubble),
                     tuple(self._start_pose[:2]),
                     bool(self.nav.get("allow_unknown", False)))
        if signature != self._bubble_signature:
            from navigation_core.exploration_adapters import from_host_grid
            from navigation_core.exploration_grid import blocked_mask, start_bubble_mask
            allow_unknown = bool(self.nav.get("allow_unknown", False))
            canonical = from_host_grid(grid)
            start = canonical.world_to_index(*self._start_pose[:2])
            base = blocked_mask(canonical, radius, allow_unknown=allow_unknown)
            self._bubble_blocked = start_bubble_mask(canonical, base, start, bubble, radius,
                                                     self._start_exit or None,
                                                     allow_unknown=allow_unknown)
            self._bubble_signature = signature
        return self._bubble_blocked

    def ingest_obstacles(self, payload: dict | None, now: float | None = None) -> int:
        """Feed real-time obstacle observations into the local cost map."""
        if not self._local_cost_enabled:
            return 0
        return self.local_cost.ingest(payload, now)

    def _avoid_with_local_cost(self, now, grid, blocked, pose, speed, angular,
                               max_speed, max_yaw, target):
        """Detour around observed obstacles; stop when no short arc is safe."""
        if not self._local_cost_enabled or not self.local_cost.active(now):
            self._blocked_since = None
            self._person_hold_until = 0.0
            self._tracking.pop("local_cost", None)
            self._tracking.pop("person_hold", None)
            return self._safe_command(grid, blocked, pose, speed, angular)
        self._tracking["local_cost"] = self.local_cost.snapshot(now)
        person = self.local_cost.person_near(
            pose, now, float(self.nav.get("person_stop_radius_m", 1.2)),
            float(self.nav.get("person_stop_forward_m", .6)))
        if person is not None:
            self._person_hold_until = now + float(self.nav.get("person_hold_s", 1.0))
        if now < self._person_hold_until:
            self._tracking["person_hold"] = True
            self._message = "检测到人员，先停车观察"
            self._blocked_since = None
            return 0.0, 0.0
        self._tracking["person_hold"] = False
        best = None
        for velocity, turn in self._detour_candidates(speed, angular, max_speed, max_yaw):
            if not self._arc_clear(now, grid, blocked, pose, velocity, turn):
                continue
            score = self._candidate_score(velocity, turn, speed, angular)
            if best is None or score > best[0]:
                best = (score, velocity, turn)
        if best is None:
            if self._blocked_since is None:
                self._blocked_since = now
                self._message = "前方受阻，停车等待新观测"
            elif now - self._blocked_since >= float(self.nav.get("blocked_wait_s", 3.0)):
                self.finish("blocked", "持续受阻且没有安全绕行，切换下一个前沿")
                return 0.0, 0.0
            return 0.0, 0.0
        self._blocked_since = None
        _, velocity, turn = best
        if abs(velocity - speed) > 1e-9 or abs(turn - angular) > 1e-9:
            self._message = "局部绕行"
        self._tracking["local_command"] = [velocity, turn]
        return velocity, turn

    def _detour_candidates(self, speed, angular, max_speed, max_yaw):
        speeds = [speed]
        for scale in (.75, .5, .35):
            if speed * scale >= .03:
                speeds.append(speed * scale)
        offsets = (0., .18, -.18, .35, -.35, .55, -.55)
        # Only translating arcs count as a detour; in-place turns are handled
        # by the heading-error branch and never pretend to resolve a blockage.
        return [(velocity, max(-max_yaw, min(max_yaw, angular + offset)))
                for velocity in speeds for offset in offsets]

    def _candidate_score(self, velocity, turn, speed, angular):
        # Prefer keeping speed and the path-pursuit turn; penalise extra turning.
        return velocity - .35 * abs(turn - angular) - .05 * abs(turn)

    def _arc_clear(self, now, grid, blocked, pose, velocity, turn):
        horizon = float(self.nav.get("detour_horizon_s", 3.0))
        step_s = max(.02, float(self.nav.get("detour_step_s", .1)))
        steps = max(1, int(math.ceil(horizon / step_s)))
        x, y = float(pose[0]), float(pose[1])
        yaw = math.radians(float(pose[2]))
        for index in range(1, steps + 1):
            elapsed = horizon * index / steps
            if abs(turn) > 1e-9:
                px = x + velocity / turn * (math.sin(yaw + turn * elapsed) - math.sin(yaw))
                py = y - velocity / turn * (math.cos(yaw + turn * elapsed) - math.cos(yaw))
            else:
                px = x + velocity * elapsed * math.cos(yaw)
                py = y + velocity * elapsed * math.sin(yaw)
            if self.local_cost.blocked(px, py, now):
                return False
            cell = grid.world_to_index(px, py)
            if not grid.contains_cell(*cell):
                return False
            if blocked[cell[1] * grid.width + cell[0]]:
                return False
        return True

    def _replan(self, now: float, pose: tuple[float, float, float], grid: GridMap) -> None:
        if not self._escape and getattr(self, "_reselect_on_block", False):
            self.finish("blocked", "探索路径受阻，已停车等待重新规划")
            return
        if self._escape:
            # The escape line is fixed and was checked on the raw mask; a new
            # obstruction aborts instead of planning through the start bubble.
            self.finish("blocked", "起点脱离直线受阻，已停车")
            return
        start_inflate = 0.0
        if (self._start_inflate and self._start_pose is not None
                and math.dist(pose[:2], self._start_pose[:2])
                <= self._start_exit + grid.resolution):
            start_inflate = self._start_inflate
        result = plan_path(grid, pose[:2], self._goal[:2],
                           inflate_m=float(self.nav.get("inflate_m", 0.30)),
                           allow_unknown=bool(self.nav.get("allow_unknown", False)),
                           shared_core=bool(self.nav.get("shared_exploration_core_enabled", False)),
                           exploration_controller=self.nav.get("exploration_controller", "legacy"),
                           start_inflate_m=start_inflate,
                           start_exit_m=self._start_exit or None,
                           # The accepted endpoint was already validated; a map
                           # update that now blocks it must stop, not silently
                           # walk the destination away from the operator's pick.
                           goal_snap_m=None)
        if not result.ok:
            self.finish("blocked", "地图路径受阻，已停车：" + result.reason)
            return
        self._path = result.path
        self._planned_at = now
        self._last_progress_distance = _path_length(result.path)
        self._last_progress_time = now
        self._last_heading_error = math.inf
        self._message = "地图路径变化，已停车并重新规划"

    def _safe_command(self, grid: GridMap, blocked: bytes,
                      pose: tuple[float, float, float], linear: float,
                      angular: float) -> tuple[float, float]:
        horizon = max(0.5, float(self.nav.get("collision_horizon_s", 1.0)))
        if self._preview_clear(grid, blocked, pose, linear, angular, horizon):
            return linear, angular
        for scale in (.75, .5, .25):
            reduced = linear * scale
            if abs(reduced) >= .03 and self._preview_clear(grid, blocked, pose, reduced, angular, horizon):
                self._message = "预测轨迹接近地图障碍，减速跟踪"
                return reduced, angular
        self._message = "预测轨迹接近地图障碍，停车调整朝向"
        return 0.0, angular

    def _preview_clear(self, grid, blocked, pose, linear, angular, horizon) -> bool:
        steps = max(1, math.ceil(abs(linear) * horizon / (grid.resolution * 0.5)),
                    math.ceil(abs(angular) * horizon / 0.1))
        x, y, yaw_deg = pose
        yaw = math.radians(yaw_deg)
        previous = (x, y)
        for step in range(1, steps + 1):
            elapsed = horizon * step / steps
            if abs(angular) > 1e-6:
                point = (x + linear / angular * (math.sin(yaw + angular * elapsed) - math.sin(yaw)),
                         y - linear / angular * (math.cos(yaw + angular * elapsed) - math.cos(yaw)))
            else:
                point = (x + linear * elapsed * math.cos(yaw),
                         y + linear * elapsed * math.sin(yaw))
            if not self._visible(grid, blocked, previous, point):
                return False
            previous = point
        return True

    def update(self, now: float, pose: tuple[float, float, float],
               grid: GridMap | None = None,
               linear_speed_m_s: float | None = None) -> tuple[float, float] | None:
        """返回本周期期望速度 ``(linear, angular)``；None 表示无活动导航。"""
        with self._lock:
            if self._state not in ("following", "aligning"):
                return None
            if self._goal is None or len(self._path) < 2:
                self.cancel("路径为空")
                return None
            nav = self.nav
            self._tracking = {"timestamp_monotonic_s": now, "phase": self._state}
            x, y, yaw_deg = pose
            if not all(math.isfinite(value) for value in pose):
                self.finish("blocked", "定位坐标无效，已停车")
                return 0.0, 0.0
            max_speed = min(float(nav.get("max_speed_m_s", 0.18)),
                            float(self.limits.get("max_forward_m_s", 0.3)))
            max_yaw = min(float(nav.get("max_yaw_rad_s", 0.6)),
                          float(self.limits.get("max_yaw_rad_s", 0.8)))
            if max_speed == 0.0 and max_yaw == 0.0:
                self._motion_time = self._last_progress_time = now
                self._message = "导航速度上限为零，停车等待调整"
                return 0.0, 0.0
            # 重规划改变路径和目标方位，不等于机器人实际移动。此看门狗
            # 独立于路径进度，防止重复重规划不断重置停车超时。
            previous = self._motion_pose
            if (previous is None or math.dist(pose[:2], previous[:2]) >= 0.03
                    or abs(wrap_deg(yaw_deg - previous[2])) >= 3.0):
                self._motion_pose = tuple(pose)
                self._motion_time = now
            timeout = max(1.0, float(nav.get("stuck_timeout_s", 8.0)))
            if now - self._motion_time > timeout:
                self.finish("stuck", f"超过 {timeout:g} 秒没有位置或朝向变化，导航中止")
                return 0.0, 0.0
            grid = grid or self._grid
            if grid is None:
                self.finish("blocked", "导航地图不可用，已停车")
                return 0.0, 0.0
            self._grid = grid
            blocked = self._blocked_for(grid)
            if self._escape:
                blocked = self._raw_blocked_for(grid)
            elif (self._start_inflate and self._start_pose is not None
                    and math.dist((x, y), self._start_pose[:2])
                    <= self._start_exit + grid.resolution):
                blocked = self._start_bubbled(grid, self._start_inflate)
            self._path = _remaining_path(self._path, (x, y))
            check_path = [(x, y), *self._path]
            if not all(self._visible(grid, blocked, a, b)
                       for a, b in zip(check_path, check_path[1:])):
                self._replan(now, pose, grid)
                return 0.0, 0.0
            self._remaining_distance = _path_length(check_path)
            goal_x, goal_y, goal_yaw = self._goal
            distance = math.hypot(goal_x - x, goal_y - y)
            self._distance = distance
            self._tracking["goal_distance_m"] = distance
            tolerance = float(nav.get("tolerance_m", 0.15))
            yaw_tolerance = math.radians(float(nav.get("yaw_tolerance_deg", 15.0)))

            if distance <= tolerance:
                # 终点朝向对齐
                if goal_yaw is not None:
                    error = wrap_deg(goal_yaw - yaw_deg)
                    self._tracking["goal_yaw_error_deg"] = error
                    self._tracking["desired_heading_deg"] = float(goal_yaw)
                    self._tracking["heading_error_deg"] = error
                    if abs(error) > math.degrees(yaw_tolerance):
                        self._state = "aligning"
                        self._tracking["phase"] = "aligning"
                        self._message = "已到点，正在对齐朝向"
                        if not self._record_progress(now, abs(math.radians(error))):
                            return 0.0, 0.0
                        angular, _ = final_heading_command(
                            math.radians(yaw_deg), math.radians(goal_yaw), max_yaw, yaw_tolerance)
                        return 0.0, angular
                self.finish("arrived", "已到达目标点")
                return 0.0, 0.0

            # 从当前位置在路径上的投影选前视点，障碍拐角处缩短前视距离。
            lookahead = max(0.15, adaptive_lookahead_distance(nav, linear_speed_m_s))
            target = lookahead_target(self._path, lookahead, (x, y))
            while not self._visible(grid, blocked, (x, y), target):
                lookahead *= 0.5
                if lookahead < grid.resolution * 0.25:
                    self._replan(now, pose, grid)
                    return 0.0, 0.0
                target = lookahead_target(self._path, lookahead, (x, y))

            self._tracking.update(lookahead_distance_m=lookahead,
                                  lookahead_target_map_m=list(target),
                                  velocity_feedback_m_s=linear_speed_m_s)

            yaw_rad = math.radians(yaw_deg)
            path_geometry = _path_tracking_geometry(self._path, (x, y))
            speed, angular, error = tracking_command(
                (x, y, yaw_rad), target, max_speed, max_yaw,
                distance, tolerance,
            )
            target_heading = math.atan2(target[1] - y, target[0] - x)
            self._tracking.update(
                cross_track_error_signed_m=path_geometry[0],
                path_tangent_heading_rad=path_geometry[1],
                remaining_path_projection_m=path_geometry[2],
                remaining_path_segment_index=path_geometry[3],
                desired_heading_rad=target_heading,
                desired_heading_deg=math.degrees(target_heading),
                heading_error_rad=error,
                heading_error_deg=math.degrees(error),
                controller_raw_command=[speed, angular],
            )
            self._state = "following"
            if not self._record_progress(now, abs(error)):
                self._tracking["controller_command"] = [0.0, 0.0]
                return 0.0, 0.0
            if abs(error) > 0.9:
                # 偏差太大先原地转向，避免画大弧
                self._message = "原地转向目标方向"
                self._tracking["controller_command"] = [0.0, angular]
                return 0.0, angular
            self._message = "跟踪路径中"
            safe_command = self._avoid_with_local_cost(
                now, grid, blocked, pose, speed, angular, max_speed, max_yaw, target)
            self._tracking["controller_command"] = [safe_command[0], safe_command[1]]
            self._tracking["collision_preview_limited"] = (
                abs(safe_command[0] - speed) > 1e-9
                or abs(safe_command[1] - angular) > 1e-9)
            return safe_command

    def _record_progress(self, now: float, heading_error: float) -> bool:
        # 绕障时允许暂时远离终点。前进进度按剩余路径长度判断，转向按角误差判断。
        if self._remaining_distance < self._last_progress_distance - 0.03:
            self._last_progress_distance = self._remaining_distance
            self._last_progress_time = now
        if heading_error > self._last_heading_error + 0.2:
            self._last_heading_error = heading_error
        if heading_error < self._last_heading_error - 0.05:
            self._last_heading_error = heading_error
            self._last_progress_time = now
        timeout = max(1.0, float(self.nav.get("stuck_timeout_s", 8.0)))
        if now - self._last_progress_time > timeout:
            self.finish("stuck", f"超过 {timeout:g} 秒没有路径或转向进展，导航中止")
            return False
        return True

    # ------------------------------------------------------------------ 快照
    def snapshot(self) -> NavSnapshot:
        with self._lock:
            goal = list(self._goal) if self._goal else None
            path = [[round(px, 3), round(py, 3)] for px, py in self._path[:600]]
            return NavSnapshot(
                active=self._state in ("following", "aligning"),
                state=self._state,
                goal=goal,
                path=path,
                distance_m=None if self._distance is None else round(self._distance, 3),
                message=self._message,
                progress=self._progress(),
                planned_at=self._planned_at,
                tracking=dict(self._tracking),
            )

    def _progress(self) -> float:
        if self._state == "arrived":
            return 1.0
        if self._start_distance <= 1e-6 or self._distance is None:
            return 0.0
        return clamp(1.0 - self._remaining_distance / self._start_distance, 0.0, 1.0)

    @property
    def state(self) -> str:
        with self._lock:
            return self._state
