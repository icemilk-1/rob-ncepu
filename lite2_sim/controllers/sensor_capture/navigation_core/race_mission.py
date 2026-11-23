"""Pure race-mission state machine: one start, short goals, finish report.

The module has no ROS, thread, clock or motion dependency.  The onboard runtime
feeds it the current map/pose/nav state and executes its returned goals through
the existing HostNode.set_goal / SafetyCore / execution-guard chain.  It never
writes to the map and never emits a velocity.
"""
from __future__ import annotations

import math

from navigation_core.exploration_grid import ExplorationGrid, blocked_mask, line_clear

try:  # Host GridMap -> canonical grid; tests may pass ExplorationGrid directly.
    from navigation_core.exploration_adapters import from_host_grid
except Exception:  # pragma: no cover - import guard for minimal deployments
    from_host_grid = None


DEFAULTS = dict(
    min_goal_distance_m=0.60,
    max_goal_distance_m=2.00,
    inflate_m=0.45,
    heading_offsets_deg=(-60, -40, -20, 0, 20, 40, 60),
    goal_timeout_s=25.0,
    wait_timeout_s=12.0,
    fault_timeout_s=10.0,
    finish_ack_timeout_s=2.0,
    max_goal_failures=3,
    finish_radius_m=0.50,
)


def _num(value, default, low=0.0, high=1e9):
    try:
        value = float(value)
    except (TypeError, ValueError, OverflowError):
        return float(default)
    if not math.isfinite(value):
        return float(default)
    return min(high, max(low, value))


def _valid_point(point):
    try:
        x, y = float(point[0]), float(point[1])
    except (TypeError, ValueError, IndexError):
        return None
    if not (math.isfinite(x) and math.isfinite(y)):
        return None
    return x, y


class RaceMission(object):
    """Bounded race task with an explicit finish confirmation and ack retry."""

    TERMINAL = ("completed", "failed", "cancelled")

    def __init__(self, cfg=None, finish_region=None, task_id=None):
        source = cfg if isinstance(cfg, dict) else {}
        self.cfg = dict(DEFAULTS)
        for key, default in DEFAULTS.items():
            if key == "heading_offsets_deg":
                continue
            self.cfg[key] = _num(source.get(key), default)
        offsets = source.get("heading_offsets_deg", DEFAULTS["heading_offsets_deg"])
        try:
            self.cfg["heading_offsets_deg"] = tuple(float(value) for value in offsets)
        except (TypeError, ValueError):
            self.cfg["heading_offsets_deg"] = DEFAULTS["heading_offsets_deg"]
        self.task_id = str(task_id or "")
        self.finish_region = self._region(finish_region)
        self.status = "waiting_start"
        self.reason = "not_started"
        self.goal = None
        self.goal_since = None
        self.segment = 0
        self.failures = 0
        self.started_at = None
        self.updated_at = None
        self.wait_since = None
        self.fault_since = None
        self.finish_confirmed = False
        self.finish_confirmed_at = None
        self.finish_acknowledged = False
        self.finish_attempt = 0
        self.finish_report = None
        self.last_finish_report_at = None
        self.events = []
        self._event_cursor = 0
        self.last_nav_state = ""
        self.last_pose = None

    # ------------------------------------------------------------------ config
    @staticmethod
    def _region(region):
        if not isinstance(region, dict):
            return None
        point = _valid_point((region.get("x"), region.get("y")))
        if point is None:
            return None
        radius = _num(region.get("radius_m"), 0.5, 0.05, 10.0)
        return dict(x=point[0], y=point[1], radius_m=radius)

    def _emit(self, code, message, **detail):
        event = dict(code=str(code), message=str(message), status=self.status,
                     segment=self.segment, goal=list(self.goal) if self.goal else None)
        event.update(detail)
        self.events.append(event)
        # Keep the public log bounded; the runtime only needs recent evidence.
        if len(self.events) > 200:
            del self.events[:100]

    def drain_events(self):
        pending = self.events[self._event_cursor:]
        self._event_cursor = len(self.events)
        return [dict(item) for item in pending]

    # ------------------------------------------------------------------ state
    def start(self, now=None):
        now = _now(now)
        if self.status not in ("waiting_start",) + self.TERMINAL:
            return self.snapshot()
        self.status = "waiting_for_map"
        self.reason = "waiting_for_first_map"
        self.started_at = now
        self.updated_at = now
        self.goal = None
        self.wait_since = now
        self.fault_since = None
        self.finish_confirmed = False
        self.finish_acknowledged = False
        self.finish_report = None
        self._emit("race_started", "赛道任务已启动，等待首份有效地图和定位")
        return self.snapshot()

    def pause(self, reason="paused", now=None):
        if self.status in self.TERMINAL:
            return self.snapshot()
        self.status = "paused"
        self.reason = str(reason)
        self.updated_at = _now(now)
        self.goal = None
        self._emit("race_paused", self.reason)
        return self.snapshot()

    def resume(self, now=None):
        if self.status != "paused":
            return self.snapshot()
        self.status = "waiting_for_map"
        self.reason = "waiting_for_map_after_resume"
        self.updated_at = _now(now)
        self.wait_since = self.updated_at
        self._emit("race_resumed", "赛道任务继续")
        return self.snapshot()

    def cancel(self, reason="cancelled", now=None):
        if self.status in self.TERMINAL:
            return self.snapshot()
        self.status = "cancelled"
        self.reason = str(reason)
        self.updated_at = _now(now)
        self.goal = None
        self._emit("race_cancelled", self.reason)
        return self.snapshot()

    def confirm_finish(self, now=None):
        """External finish evidence (mock referee or test input)."""
        if self.status in self.TERMINAL:
            return self.snapshot()
        self.finish_confirmed = True
        self.finish_confirmed_at = _now(now)
        self._emit("race_finish_confirmed", "终点已由外部确认")
        return self.snapshot()

    def note_goal_rejected(self, reason="goal_rejected", now=None):
        """Runtime rejected a selected goal (map race, admission, planner)."""
        if self.status in self.TERMINAL:
            return self.snapshot()
        self.failures += 1
        self.goal = None
        self.goal_since = None
        self.updated_at = _now(now)
        self._emit("race_goal_rejected", str(reason), failures=self.failures)
        if self.failures >= int(self.cfg["max_goal_failures"]):
            self.status = "failed"
            self.reason = "goal_rejected_limit"
            self._emit("race_failed", self.reason)
        return self.snapshot()

    def mark_finish_acknowledged(self, now=None):
        if not self.finish_confirmed:
            return self.snapshot()
        self.finish_acknowledged = True
        self.status = "completed"
        self.reason = "finish_receipt_acknowledged"
        self.updated_at = _now(now)
        self._emit("race_completed", "终点结束回执已确认")
        return self.snapshot()

    # ------------------------------------------------------------------ tick
    def tick(self, *, now, grid, pose, localization_valid, map_valid,
             nav_state, stationary=False, estop=False):
        now = _now(now)
        self.updated_at = now
        self.last_nav_state = str(nav_state or "")
        pose_xy = _valid_point(pose)
        if pose_xy is not None:
            self.last_pose = pose_xy

        # A terminal task never generates a new goal; it only retries a finish
        # report whose acknowledgement has not arrived.
        if self.status in self.TERMINAL:
            return self._decision(stop=True)
        # Pause is an explicit operator state: only RESUME may leave it.  A
        # valid map/localization must never silently resume the task.
        if self.status == "paused":
            return self._decision(stop=True)

        if estop:
            self.status = "paused"
            self.reason = "estop"
            self.goal = None
            self._emit("race_paused", "急停，赛道任务停车")
            return self._decision(stop=True)

        if not localization_valid or not map_valid or grid is None or pose_xy is None:
            self.goal = None
            self.status = "waiting_for_map"
            self.reason = ("localization_invalid" if not localization_valid
                           else "map_invalid" if not map_valid
                           else "pose_missing")
            if self.fault_since is None:
                self.fault_since = now
            elif now - self.fault_since > self.cfg["fault_timeout_s"]:
                self.status = "failed"
                self.reason = "input_fault_timeout:" + self.reason
                self._emit("race_failed", self.reason)
            return self._decision(stop=True)
        self.fault_since = None

        # Finish region has priority over selecting another short goal.  Entering
        # the region only stops and declares "finishing"; success still needs
        # an explicit external confirmation (mock referee / test input).
        if self._in_finish_region(pose_xy):
            self.finish_confirmed_at = self.finish_confirmed_at or now
            return self._tick_finish(now, stationary)
        if self.finish_confirmed:
            return self._tick_finish(now, stationary)

        if self.goal is not None:
            if self.last_nav_state == "arrived":
                self.segment += 1
                self.goal = None
                self.goal_since = None
                self.failures = 0
                self._emit("race_segment_reached", "到达短目标，继续下一段")
            elif self.last_nav_state in ("blocked", "stuck"):
                self.failures += 1
                self.goal = None
                self.goal_since = None
                self._emit("race_goal_blocked", "短目标受阻，重选",
                           failures=self.failures)
                if self.failures >= int(self.cfg["max_goal_failures"]):
                    self.status = "failed"
                    self.reason = "goal_blocked_limit"
                    self._emit("race_failed", self.reason)
                    return self._decision(stop=True)
            elif (self.goal_since is not None and
                  now - self.goal_since > self.cfg["goal_timeout_s"]):
                self.failures += 1
                self.goal = None
                self.goal_since = None
                self._emit("race_goal_timeout", "短目标超时，重选",
                           failures=self.failures)
                if self.failures >= int(self.cfg["max_goal_failures"]):
                    self.status = "failed"
                    self.reason = "goal_timeout_limit"
                    self._emit("race_failed", self.reason)
                    return self._decision(stop=True)

        if self.goal is None:
            goal = self._select_goal(grid, pose_xy, pose)
            if goal is None:
                self.status = "waiting_for_clearance"
                self.reason = "no_safe_short_goal"
                self.goal = None
                self.wait_since = self.wait_since or now
                if now - self.wait_since > self.cfg["wait_timeout_s"]:
                    self.status = "failed"
                    self.reason = "no_safe_goal_timeout"
                    self._emit("race_failed", self.reason)
                else:
                    self._emit("race_waiting", "前方没有安全短目标，停车等待新图")
                return self._decision(stop=True)
            self.goal = goal
            self.goal_since = now
            self.wait_since = None
            self.status = "driving"
            self.reason = "short_goal_selected"
            self._emit("race_goal_selected", "赛道短目标已选择",
                       goal=list(goal), segment=self.segment)
            return self._decision(stop=False, goal=goal)

        self.status = "driving"
        self.reason = "tracking_short_goal"
        return self._decision(stop=False)

    # ------------------------------------------------------------------ finish
    def _tick_finish(self, now, stationary):
        self.status = "finishing"
        self.reason = "finishing"
        self.goal = None
        if not self.finish_confirmed:
            return self._decision(stop=True)
        if not stationary:
            self.reason = "finish_waiting_for_stationary"
            return self._decision(stop=True)
        if self.finish_acknowledged:
            self.status = "completed"
            self.reason = "finish_receipt_acknowledged"
            return self._decision(stop=True)
        if self.finish_report is None:
            self.finish_report = dict(
                task_id=self.task_id,
                status="finished",
                finish_region=dict(self.finish_region) if self.finish_region else None,
                pose=list(self.last_pose) if self.last_pose else None,
                first_confirmed_at=self.finish_confirmed_at,
                attempt=0,
                dedupe_key="race-finish:" + self.task_id,
            )
            self.last_finish_report_at = now
            self._emit("race_finish_report", "终点已确认且已静止，发送结束回执")
        elif now - (self.last_finish_report_at or now) >= self.cfg["finish_ack_timeout_s"]:
            self.finish_attempt += 1
            self.finish_report["attempt"] = self.finish_attempt
            self.last_finish_report_at = now
            self._emit("race_finish_retry", "结束回执未确认，保持停车并重试",
                       attempt=self.finish_attempt)
        self.status = "finish_pending"
        self.reason = "finish_receipt_pending"
        return self._decision(stop=True, finish_report=dict(self.finish_report))

    # ------------------------------------------------------------------ goals
    def _in_finish_region(self, pose_xy):
        region = self.finish_region
        if not region:
            return False
        return math.hypot(pose_xy[0] - region["x"], pose_xy[1] - region["y"]) <= region["radius_m"]

    def _canonical(self, grid):
        if isinstance(grid, ExplorationGrid):
            return grid
        if from_host_grid is None:
            return None
        try:
            return from_host_grid(grid)
        except Exception:
            return None

    def _select_goal(self, grid, pose_xy, pose):
        canonical = self._canonical(grid)
        if canonical is None:
            return None
        try:
            blocked = blocked_mask(canonical, self.cfg["inflate_m"], allow_unknown=False)
        except Exception:
            return None
        start = canonical.world_to_index(*pose_xy)
        if not canonical.contains_cell(*start) or blocked[start[1] * canonical.width + start[0]]:
            return None
        try:
            yaw = math.radians(float(pose[2]))
        except (TypeError, ValueError, IndexError):
            yaw = 0.0
        best = None
        best_score = -float("inf")
        distances = []
        distance = self.cfg["min_goal_distance_m"]
        while distance <= self.cfg["max_goal_distance_m"] + 1e-9:
            distances.append(distance)
            distance += 0.30
        for offset_deg in self.cfg["heading_offsets_deg"]:
            heading = yaw + math.radians(offset_deg)
            dx, dy = math.cos(heading), math.sin(heading)
            for distance in distances:
                point = (pose_xy[0] + dx * distance, pose_xy[1] + dy * distance)
                cell = canonical.world_to_index(*point)
                if not canonical.contains_cell(*cell):
                    continue
                if not canonical.is_free(*cell) or blocked[cell[1] * canonical.width + cell[0]]:
                    continue
                if not line_clear(canonical, blocked, pose_xy, point):
                    continue
                # Prefer forward distance and small heading change.  This is a
                # short-goal selector, not a full path planner; runtime still
                # checks every goal through HostNode.set_goal.
                score = distance - 0.35 * (abs(offset_deg) / 60.0)
                if score > best_score:
                    best_score = score
                    best = point
        return best

    # ------------------------------------------------------------------ output
    def _decision(self, stop, goal=None, finish_report=None):
        return dict(
            status=self.status,
            reason=self.reason,
            goal=list(goal) if goal is not None else None,
            stop=bool(stop),
            segment=self.segment,
            failures=self.failures,
            events=self.drain_events(),
            finish_report=dict(finish_report) if finish_report else None,
        )

    def snapshot(self):
        return dict(
            task_id=self.task_id,
            status=self.status,
            reason=self.reason,
            goal=list(self.goal) if self.goal is not None else None,
            segment=self.segment,
            failures=self.failures,
            finish_region=dict(self.finish_region) if self.finish_region else None,
            finish_confirmed=self.finish_confirmed,
            finish_acknowledged=self.finish_acknowledged,
            finish_attempt=self.finish_attempt,
            finish_report=dict(self.finish_report) if self.finish_report else None,
            started_at=self.started_at,
            updated_at=self.updated_at,
        )


def _now(value):
    try:
        value = float(value)
    except (TypeError, ValueError, OverflowError):
        return 0.0
    return value if math.isfinite(value) else 0.0