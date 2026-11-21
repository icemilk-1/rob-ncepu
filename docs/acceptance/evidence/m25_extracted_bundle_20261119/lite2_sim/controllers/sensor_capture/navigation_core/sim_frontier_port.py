"""Port the existing MuJoCo frontier planner to immutable Host map snapshots.

Only map/angle adaptation and bounded mission memory live here. Frontier ranking,
reachability and A* remain owned by ``planner.plan_grid``. The hard mask retains
Host's exact metric inflation of BOTH unknown and occupied cells. The separate
observation band allows selecting safe viewpoints near unknown space; it grants
no permission to traverse that space. This module has no ROS/SDK dependencies.
"""

import math

import numpy as np

from navigation_core.exploration_grid import ExplorationGrid, blocked_mask, line_clear
from navigation_core.planner import PlanResult, plan_grid


DEFAULTS = dict(inflate_m=.45, min_goal_distance_m=.8, max_goal_distance_m=15.,
                blacklist_radius_m=.3, blacklist_ttl_s=30., goal_hold_s=2.,
                switch_improvement=.25, frontier_rearward_penalty=2.)


def _number(value, fallback):
    try:
        value = float(value)
    except (TypeError, ValueError, OverflowError):
        return float(fallback)
    return value if math.isfinite(value) and value >= 0. else float(fallback)


def _point(value):
    if value is None or len(value) < 2:
        raise ValueError("A finite map-frame point is required")
    point = (float(value[0]), float(value[1]))
    if not all(math.isfinite(v) for v in point):
        raise ValueError("A finite map-frame point is required")
    return point


class SimPortedGrid(object):
    """Frozen Host GridMap exposed through the native simulator grid contract.

    Host origin yaw is degrees; the canonical geometry uses radians. Occupancy
    probabilities retain Host's threshold (>=50 occupied, <0 unknown). Public
    arrays are read-only and no references to mutable Host map data survive.
    ``source_stamp`` is preserved as metadata, never compared to a Host clock.
    """

    def __init__(self, host_grid, inflate_m=.45):
        self.inflate_m = float(inflate_m)
        if not math.isfinite(self.inflate_m) or self.inflate_m < 0.:
            raise ValueError("Invalid inflation radius")
        width, height = int(host_grid.width), int(host_grid.height)
        raw = bytes(host_grid.data)
        if len(raw) != width * height:
            raise ValueError("Map data does not match its dimensions")
        signed = np.frombuffer(raw, dtype=np.int8).reshape(height, width)
        values = np.where(signed < 0, -1, np.where(signed >= 50, 100, 0))
        origin = tuple(float(v) for v in host_grid.origin)
        if len(origin) != 3:
            raise ValueError("Map origin requires x, y and yaw in degrees")
        self.canonical = ExplorationGrid(width, height, host_grid.resolution,
            (origin[0], origin[1], math.radians(origin[2])), values,
            frame_id=getattr(host_grid, "name", "map"),
            session_id=getattr(host_grid, "session_id", "map"),
            revision=getattr(host_grid, "content_revision", None))
        self.width, self.height = width, height
        self.resolution = self.canonical.resolution
        self.source_stamp = getattr(host_grid, "source_stamp", None)
        self.log_odds = np.where(values == 0, -1., np.where(values >= 50, 1., 0.))
        self.log_odds.flags.writeable = False
        self.frontier_seed_unknown = values < 0
        self.frontier_seed_unknown.flags.writeable = False
        # Occupied-only geometry is used exclusively for observational-band
        # diffusion. Every search and shortcut uses self.inflated() instead.
        observation_grid = ExplorationGrid(width, height, self.resolution,
            self.canonical.origin, np.where(values >= 50, 100, 0))
        self.frontier_expansion_blocked = self._mask(observation_grid, self.inflate_m)
        self.frontier_radius_m = self.inflate_m + .15
        self.strict_goal = True
        self.strict_frontier_min_distance = True
        self.frontier_min_distance_m = .8
        self.frontier_max_distance_m = 15.
        self.frontier_visits = np.zeros((height, width), dtype=np.float32)
        self.frontier_visits_threshold = .5
        self.frontier_rearward_penalty = 2.
        self.frontier_heading_rad = None
        self.frontier_candidates = []
        self.frontier_raw_candidate_count = 0
        self.frontier_reachable_costs = {}

    @staticmethod
    def _mask(grid, radius_m):
        mask = np.frombuffer(blocked_mask(grid, radius_m), dtype=np.uint8)
        mask = mask.reshape(grid.height, grid.width).astype(bool)
        mask.flags.writeable = False
        return mask

    def world_to_cell(self, x, y):
        if not math.isfinite(float(x)) or not math.isfinite(float(y)):
            return None
        cell = self.canonical.world_to_index(x, y)
        return cell if self.canonical.contains_cell(*cell) else None

    def cell_to_world(self, column, row):
        return self.canonical.cell_center(column, row)

    def inflated(self, radius_m, occupied_threshold, extra=None):
        # occupied_threshold cannot change the Host occupancy interpretation.
        mask = self._mask(self.canonical, radius_m)
        if extra is not None:
            hazards = np.asarray(extra, dtype=bool).reshape(self.height, self.width)
            geometry = ExplorationGrid(self.width, self.height, self.resolution,
                self.canonical.origin, np.where(hazards, 100, 0))
            mask = mask | self._mask(geometry, radius_m)
            mask.flags.writeable = False
        return mask

    def smooth(self, cells, blocked):
        """Keep native path cells, using conservative rotated-map supercover."""
        if not cells:
            return []
        blocked = np.asarray(blocked, dtype=np.uint8).reshape(-1).tobytes()
        result, index = [cells[0]], 0
        while index < len(cells) - 1:
            last = min(len(cells) - 1, index + 40)
            while last > index + 1 and not line_clear(self.canonical, blocked,
                    self.cell_to_world(*cells[index]), self.cell_to_world(*cells[last])):
                last -= 1
            if not line_clear(self.canonical, blocked, self.cell_to_world(*cells[index]),
                              self.cell_to_world(*cells[last])):
                return []
            result.append(cells[last])
            index = last
        return result


def _exact_path(snapshot, result, start_xy, goal_xy=None):
    """Connect exact requested endpoints without unsafe smoothing shortcuts."""
    if not result.has_path:
        return result
    path = list(result.path)
    if (result.target_xy is not None and snapshot.world_to_cell(*path[-1]) !=
            snapshot.world_to_cell(*result.target_xy)):
        return PlanResult("path_geometry_rejected", goal_xy=result.goal_xy,
                          reason="native_path_did_not_reach_its_target")
    hard = blocked_mask(snapshot.canonical, snapshot.inflate_m)
    if len(path) > 1 and line_clear(snapshot.canonical, hard, start_xy, path[1]):
        path[0] = start_xy
    elif path[0] != start_xy:
        path.insert(0, start_xy)
    if goal_xy is not None:
        if len(path) > 1 and line_clear(snapshot.canonical, hard, path[-2], goal_xy):
            path[-1] = goal_xy
        elif path[-1] != goal_xy:
            path.append(goal_xy)
    if any(not line_clear(snapshot.canonical, hard, a, b)
           for a, b in zip(path, path[1:])):
        return PlanResult("path_geometry_rejected", goal_xy=result.goal_xy,
                          reason="exact_endpoint_connection_not_safe")
    return PlanResult(result.status, path, result.goal_xy, result.target_xy, result.reason)


def plan_host_goal(grid, start_xy, goal_xy, inflate_m=.45):
    """Native A* with Host's full hard mask and an exact, unsnapped goal.

    Returns the existing ``PlanResult`` type. An unreachable goal cannot fall
    back to a frontier; an invalid map or coordinate fails without a path.
    Map/pose freshness and SafetyCore remain the caller's responsibility.
    """
    try:
        start_xy, goal_xy = _point(start_xy), _point(goal_xy)
        snapshot = SimPortedGrid(grid, inflate_m)
    except (AttributeError, TypeError, ValueError, OverflowError) as error:
        return PlanResult("invalid_input", reason=str(error))
    result = plan_grid(snapshot, start_xy, goal_xy, snapshot.inflate_m, .7)
    return _exact_path(snapshot, result, start_xy, goal_xy)


class SimPortedExplorationPlanner(object):
    """Host explorer interface backed by the actual MuJoCo frontier algorithm.

    No physical recovery is performed. Suppression expires on the caller's
    monotonic clock; retained goals require strict A* on each current snapshot.
    This ranks individual safe viewpoints, as the original simulator does; Host
    clustering/info-gain parameters intentionally do not change native ranking.
    """

    def __init__(self, cfg=None):
        source = cfg if isinstance(cfg, dict) else {}
        self.cfg = {key: _number(source.get(key), default)
                    for key, default in DEFAULTS.items()}
        self.cfg["blacklist_ttl_s"] = max(.1, self.cfg["blacklist_ttl_s"])
        self.reset()

    def reset(self):
        self.goal = None
        self.score = None
        self.goal_since = 0.
        self.last_now = None
        self.session = None
        self.suppressed = []
        self.last_grid = None
        self.last_plan = PlanResult("idle")
        self._candidates = []
        self._raw_frontiers = 0
        self._reason = "idle"
        self.last_decision = dict(status="idle", reason="idle", goal=None, path=[], candidates=[])

    def _add_suppression(self, x, y, reason, now, visited=False):
        try:
            point = _point((x, y))
            timestamp = self.last_now if now is None else float(now)
            if timestamp is not None and not math.isfinite(timestamp):
                return False
        except (TypeError, ValueError, OverflowError):
            return False
        expires = None if timestamp is None else timestamp + self.cfg["blacklist_ttl_s"]
        self.suppressed.append(dict(point=point, reason=str(reason), expires=expires,
                                    visited=bool(visited)))
        # Failed/visited targets cannot be retained by goal hysteresis.
        if self.goal is not None and self._suppressed(self.goal):
            self.goal, self.score = None, None
        return True

    def blacklist(self, x, y, reason="", now=None):
        return self._add_suppression(x, y, reason, now)

    def mark_visited(self, x, y, grid):
        if grid is None or self.last_now is None:
            return False
        return self._add_suppression(x, y, "visited", self.last_now, visited=True)

    def _suppressed(self, point):
        return any(math.hypot(point[0] - s["point"][0], point[1] - s["point"][1])
                   <= self.cfg["blacklist_radius_m"] + 1e-9 for s in self.suppressed)

    def _prepare(self, grid, pose):
        snapshot = SimPortedGrid(grid, self.cfg["inflate_m"])
        snapshot.frontier_heading_rad = math.radians(float(pose[2])) if len(pose) >= 3 else None
        snapshot.frontier_rearward_penalty = self.cfg["frontier_rearward_penalty"]
        snapshot.frontier_min_distance_m = self.cfg["min_goal_distance_m"]
        snapshot.frontier_max_distance_m = self.cfg["max_goal_distance_m"]
        for item in self.suppressed:
            point, radius = item["point"], self.cfg["blacklist_radius_m"]
            centre = snapshot.canonical.world_to_index(*point)
            pad = int(math.ceil(radius / snapshot.resolution)) + 1
            for row in range(max(0, centre[1]-pad), min(snapshot.height, centre[1]+pad+1)):
                for col in range(max(0, centre[0]-pad), min(snapshot.width, centre[0]+pad+1)):
                    world = snapshot.cell_to_world(col, row)
                    if math.hypot(world[0]-point[0], world[1]-point[1]) <= radius + 1e-9:
                        snapshot.frontier_visits[row, col] = 3.
        snapshot.frontier_visits.flags.writeable = False
        return snapshot

    def _emit(self, result, snapshot=None, pose=None, reason=None):
        self.last_plan = result
        self._reason = reason or result.reason
        self.last_decision = dict(controller="sim_ported", status=result.status,
            reason=self._reason, goal=None if self.goal is None else list(self.goal),
            path=list(result.path), score=self.score, candidates=list(self._candidates),
            map_identity=None if snapshot is None else snapshot.canonical.identity,
            map_source_stamp=None if snapshot is None else snapshot.source_stamp,
            pose_rad=None if pose is None else list(pose[:2]) + [
                math.radians(float(pose[2])) if len(pose) >= 3 else None])
        return self.goal

    def next_goal(self, grid, pose_deg, now):
        try:
            now = float(now)
            point = _point(pose_deg)
            if len(pose_deg) >= 3 and not math.isfinite(float(pose_deg[2])):
                raise ValueError("Invalid heading")
            if not math.isfinite(now):
                raise ValueError("Invalid clock")
        except (TypeError, ValueError, OverflowError):
            self.goal, self.score = None, None
            self._candidates = []
            return self._emit(PlanResult("localization_lost", reason="invalid_pose_or_clock"))
        session = None if grid is None else (getattr(grid, "name", "map"),
                                             getattr(grid, "session_id", "map"))
        if ((self.session is not None and session is not None and session != self.session)
                or (self.last_now is not None and now < self.last_now)):
            self.reset()
        self.session, self.last_now = session, now
        for item in self.suppressed:
            if item["expires"] is None:
                item["expires"] = now + self.cfg["blacklist_ttl_s"]
        self.suppressed = [s for s in self.suppressed if now < s["expires"]]
        try:
            snapshot = self._prepare(grid, pose_deg)
        except (AttributeError, TypeError, ValueError, OverflowError) as error:
            self.goal, self.score, self.last_grid = None, None, None
            self._candidates = []
            return self._emit(PlanResult("map_invalid", reason=str(error)))
        self.last_grid = snapshot
        native = plan_grid(snapshot, point, None, self.cfg["inflate_m"], .7)
        self._candidates = [dict(goal=list(snapshot.cell_to_world(col, row)),
            score=float(score), path_length_m=float(cost * snapshot.resolution),
            cell=[col, row]) for score, cost, row, col in snapshot.frontier_candidates]
        self._raw_frontiers = snapshot.frontier_raw_candidate_count
        # If a start is blocked, even a previously safe target must stop.
        if native.status in ("start_blocked", "start_out_of_map") or (
                native.reason == "start_pose_not_observed_free"):
            self.goal, self.score = None, None
            return self._emit(native, snapshot, pose_deg, reason="start_blocked")
        best_score = None
        if native.has_path and native.target_xy is not None:
            best_score = next((c["score"] for c in self._candidates
                               if tuple(c["goal"]) == native.target_xy), None)
        retained = None
        if self.goal is not None and not self._suppressed(self.goal):
            # Hysteresis may keep a viewpoint only while it is still an eligible
            # frontier on this map and strict A* confirms the complete route.
            old_cell = snapshot.world_to_cell(*self.goal)
            old_candidate = next((c for c in self._candidates
                                  if tuple(c["cell"]) == old_cell), None)
            if (old_candidate is not None and old_candidate["path_length_m"]
                    >= self.cfg["min_goal_distance_m"]):
                old_plan = plan_grid(snapshot, point, self.goal, self.cfg["inflate_m"], .7)
                if old_plan.status == "path_found":
                    old_score = old_candidate["score"]
                    hold = now - self.goal_since < self.cfg["goal_hold_s"]
                    improve = (best_score is not None and best_score <
                               old_score - abs(old_score) * self.cfg["switch_improvement"])
                    if hold or not improve:
                        self.score = old_score
                        retained = PlanResult("exploring", old_plan.path, None, self.goal,
                                              "continuing_reachable_frontier")
        if retained is not None:
            result = _exact_path(snapshot, retained, point, self.goal)
            if result.has_path:
                return self._emit(result, snapshot, pose_deg, reason="goal_retained")
        if native.has_path and native.target_xy is not None:
            result = _exact_path(snapshot, native, point)
            if result.has_path:
                if self.goal != native.target_xy:
                    self.goal_since = now
                self.goal, self.score = native.target_xy, best_score
                return self._emit(result, snapshot, pose_deg, reason="goal_selected")
            native = result
        self.goal, self.score = None, None
        if not np.any(snapshot.frontier_seed_unknown):
            reason = "no_frontiers"
        elif self.suppressed:
            reason = "waiting_for_map"
        else:
            reason = "no_candidates"
        return self._emit(native, snapshot, pose_deg, reason=reason)

    def frontiers_preview(self, grid, limit=200):
        try:
            count = max(0, int(limit))
        except (TypeError, ValueError, OverflowError):
            count = 200
        if grid is None or self.last_grid is None:
            return []
        if (str(getattr(grid, "name", "map")), str(getattr(grid, "session_id", "map"))) != (
                self.last_grid.canonical.frame_id, self.last_grid.canonical.session_id):
            return []
        return [list(candidate["goal"]) for candidate in self._candidates[:count]]

    def stats(self):
        return dict(frontiers=len(self._candidates), raw_frontiers=self._raw_frontiers,
            blacklisted=sum(not s["visited"] for s in self.suppressed),
            visited=sum(s["visited"] for s in self.suppressed), decision_reason=self._reason,
            last_goal=None if self.goal is None else list(self.goal), last_score=self.score,
            controller="sim_ported", planning_status=self.last_plan.status)
