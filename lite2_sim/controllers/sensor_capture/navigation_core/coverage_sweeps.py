"""Short alternating coverage strips in already observed free space."""
import math

from navigation_core.exploration_grid import blocked_mask, line_clear


class CoverageSweeps:
    def __init__(self):
        self.axis = None
        self.anchor = None
        self.completed = set()
        self.pending = None
        self.next_direction = 1
        self.last_completed_lane = None

    def finish(self, goal, visited):
        if self.pending is None or tuple(goal or ()) != self.pending[2]:
            return
        segment, direction, _, _ = self.pending
        if visited:
            self.completed.add(segment)
            self.next_direction = -direction
            self.last_completed_lane = segment[0]
        self.pending = None

    def _choose_axis(self, grid, blocked, start, yaw):
        def span(angle):
            dx, dy = math.cos(angle), math.sin(angle)
            length = 0.0
            for sign in (-1, 1):
                for distance in (.5, 1., 1.5, 2.):
                    target = start[0] + sign * distance * dx, start[1] + sign * distance * dy
                    if not line_clear(grid, blocked, start, target):
                        break
                    length += .5
            return length

        headings = [yaw + step * math.pi / 12 for step in range(-5, 7)]
        return max(headings, key=lambda angle: (span(angle), -abs(angle - yaw)))

    def choose(self, grid, blocked, pose, suppressed, inflation):
        start = tuple(pose[:2])
        if self.axis is None:
            self.axis = self._choose_axis(grid, blocked, start, pose[2] if len(pose) > 2 else 0.0)
            self.anchor = start
        dx, dy = math.cos(self.axis), math.sin(self.axis)
        delta = start[0] - self.anchor[0], start[1] - self.anchor[1]
        spacing = max(.60, inflation)
        length = 1.5
        row = round((-dy * delta[0] + dx * delta[1]) / spacing)
        section = math.floor((dx * delta[0] + dy * delta[1]) / length)
        candidates = []
        for lane in range(row - 2, row + 3):
            for run in range(section - 2, section + 2):
                key = lane, run
                if key in self.completed:
                    continue
                lateral = lane * spacing
                low = (self.anchor[0] + dx * run * length - dy * lateral,
                       self.anchor[1] + dy * run * length + dx * lateral)
                high = low[0] + dx * length, low[1] + dy * length
                if not line_clear(grid, blocked, low, high):
                    continue
                for direction, entry, goal in ((1, low, high), (-1, high, low)):
                    connector = math.dist(start, entry)
                    if (connector > 2.0 or math.dist(start, goal) < .55
                            or suppressed(goal) or not line_clear(grid, blocked, start, entry)):
                        continue
                    penalty = 0.35 if direction != self.next_direction else 0.0
                    if lane == self.last_completed_lane:
                        penalty += spacing
                    candidates.append((connector + penalty, key, direction, entry, goal))
        if not candidates:
            return None
        cost, key, direction, entry, goal = min(candidates)
        self.pending = key, direction, goal, entry
        return goal, self._checked_path(grid, blocked, start, entry, goal), cost

    @staticmethod
    def _checked_path(grid, blocked, start, entry, goal):
        if not line_clear(grid, blocked, entry, goal):
            return []
        if math.dist(start, entry) <= grid.resolution * .5:
            return [start, goal] if line_clear(grid, blocked, start, goal) else []
        if line_clear(grid, blocked, start, entry):
            return [start, entry, goal]
        return []

    def retry_path(self, grid, pose, goal, inflation):
        if self.pending is None or self.pending[2] != tuple(goal):
            return None
        entry = self.pending[3]
        start = tuple(pose[:2])
        blocked = blocked_mask(grid, inflation)
        dx, dy = goal[0] - entry[0], goal[1] - entry[1]
        along = ((start[0] - entry[0]) * dx + (start[1] - entry[1]) * dy) / (dx * dx + dy * dy)
        lane_position = (entry[0] + along * dx, entry[1] + along * dy)
        if 0.0 <= along <= 1.0 and math.dist(start, lane_position) <= grid.resolution:
            return [start, goal] if line_clear(grid, blocked, start, goal) else []
        return self._checked_path(grid, blocked, start, entry, goal)
