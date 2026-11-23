"""Conservative 2-D temporal obstacle layer used by the optional ROS1 mapper.

Input points must already be transformed into the map frame at the cloud's
acquisition timestamp. This module has no ROS dependency so replay tests can
exercise the exact clearing and freshness rules.
"""
import math


def _finite(value):
    return not (math.isnan(value) or math.isinf(value))


class DynamicObstacleLayer:
    def __init__(self, enabled=True, observation_timeout=2.0,
                 free_evidence_threshold=3, dynamic_obstacle_decay=8.0,
                 local_map_window=8.0, sensor_stale_timeout=0.5):
        self.enabled = bool(enabled)
        self.observation_timeout = max(0.0, float(observation_timeout))
        self.free_evidence_threshold = max(1, int(free_evidence_threshold))
        self.dynamic_obstacle_decay = max(0.0, float(dynamic_obstacle_decay))
        self.local_map_window = max(0.0, float(local_map_window))
        self.sensor_stale_timeout = max(0.0, float(sensor_stale_timeout))
        self._geometry = None
        self._occupied = {}       # cell -> last hit time
        self._expired = set()     # unobserved dynamic cells become unknown
        self._free_streak = {}    # cell -> consecutive free scan count
        self._free_last_seen = {}
        self._cleared = set()     # confirmed ray clear, until a new hit
        self.last_scan_stamp = None
        self.last_scan_received = None
        self.revision = 0

    @staticmethod
    def _cells_on_ray(start, end):
        """Integer Bresenham cells, including endpoints."""
        x0, y0 = start
        x1, y1 = end
        dx, dy = abs(x1 - x0), abs(y1 - y0)
        sx, sy = (1 if x0 < x1 else -1), (1 if y0 < y1 else -1)
        error = dx - dy
        cells = []
        while True:
            cells.append((x0, y0))
            if (x0, y0) == (x1, y1):
                return cells
            twice = 2 * error
            if twice > -dy:
                error -= dy
                x0 += sx
            if twice < dx:
                error += dx
                y0 += sy

    def _cell(self, point, origin, resolution):
        return (int(math.floor((point[0] - origin[0]) / resolution)),
                int(math.floor((point[1] - origin[1]) / resolution)))

    def observe(self, stamp, received_at, sensor_xy, endpoints_xy,
                width, height, resolution, origin_xy, base_data=None):
        """Apply one valid cloud. Stale/invalid scans have no map side effects."""
        stamp, received_at = float(stamp), float(received_at)
        resolution = float(resolution)
        if (not self.enabled or not _finite(stamp) or stamp <= 0 or
                not _finite(received_at) or stamp > received_at or
                received_at - stamp > self.sensor_stale_timeout or
                resolution <= 0 or not _finite(resolution)):
            return {"accepted": False, "reason": "sensor_stale_or_invalid",
                    "revision": self.revision}
        geometry = (int(width), int(height), resolution,
                    float(origin_xy[0]), float(origin_xy[1]))
        if geometry != self._geometry:
            self._geometry = geometry
            self._occupied.clear()
            self._expired.clear()
            self._free_streak.clear()
            self._free_last_seen.clear()
            self._cleared.clear()
        width, height, resolution, ox, oy = geometry
        base_values = None if base_data is None else list(base_data)
        if base_values is not None and len(base_values) != width * height:
            return {"accepted": False, "reason": "map_data_geometry_mismatch",
                    "revision": self.revision}
        sensor_xy = tuple(float(v) for v in sensor_xy)
        if len(sensor_xy) != 2 or not all(_finite(v) for v in sensor_xy):
            return {"accepted": False, "reason": "invalid_sensor_origin",
                    "revision": self.revision}
        start = self._cell(sensor_xy, (ox, oy), resolution)
        if not (0 <= start[0] < width and 0 <= start[1] < height):
            return {"accepted": False, "reason": "sensor_origin_outside_map",
                    "revision": self.revision}

        hits = set()
        free = set()
        for endpoint in endpoints_xy:
            try:
                point = (float(endpoint[0]), float(endpoint[1]))
            except (TypeError, ValueError, IndexError):
                continue
            if not all(_finite(v) for v in point):
                continue
            if math.hypot(sensor_xy[0] - point[0], sensor_xy[1] - point[1]) > self.local_map_window:
                continue
            end = self._cell(point, (ox, oy), resolution)
            if not (0 <= end[0] < width and 0 <= end[1] < height):
                continue  # no assumed free space beyond the map boundary
            ray = self._cells_on_ray(start, end)
            free.update(ray[:-1])  # never clear through the current return
            hits.add(end)

        for cell in hits:
            self._occupied[cell] = received_at
            self._expired.discard(cell)
            self._free_streak.pop(cell, None)
            self._free_last_seen.pop(cell, None)
            self._cleared.discard(cell)
        for cell in free - hits:
            index = cell[1] * width + cell[0]
            is_prior_occupied = (base_values is not None and
                                 base_values[index] >= 50)
            if cell in self._occupied or cell in self._expired or is_prior_occupied:
                previous = self._free_last_seen.get(cell)
                streak = (self._free_streak.get(cell, 0) + 1
                          if previous is not None and
                          received_at - previous <= self.observation_timeout
                          else 1)
                self._free_streak[cell] = streak
                self._free_last_seen[cell] = received_at
                if streak >= self.free_evidence_threshold:
                    self._occupied.pop(cell, None)
                    self._expired.discard(cell)
                    self._free_streak.pop(cell, None)
                    self._free_last_seen.pop(cell, None)
                    self._cleared.add(cell)
        self.last_scan_stamp = stamp
        self.last_scan_received = received_at
        self.revision += 1
        return {"accepted": True, "reason": "", "hits": len(hits),
                "free_rays": len(free), "cleared": len(self._cleared),
                "occupied": len(self._occupied), "revision": self.revision}

    def merge(self, static_data, now):
        """Overlay temporal hits/confirmed clears on a signed ROS occupancy map."""
        now = float(now)
        width, height, _resolution, _ox, _oy = self._geometry or (0, 0, 0, 0, 0)
        values = list(static_data)
        if len(values) != width * height:
            raise ValueError("map data does not match dynamic layer geometry")
        # A sensor outage never converts cells to free. Expired moving returns
        # become unknown in the overlay; base-map occupancy stays conservative.
        for cell, last_hit in list(self._occupied.items()):
            if now - last_hit > self.dynamic_obstacle_decay:
                del self._occupied[cell]
                self._expired.add(cell)
                self._free_streak.pop(cell, None)
                self._free_last_seen.pop(cell, None)
        for x, y in self._cleared:
            values[y * width + x] = 0
        for x, y in self._expired:
            index = y * width + x
            values[index] = 100 if values[index] >= 50 else -1
        for (x, y), _last_hit in self._occupied.items():
            values[y * width + x] = 100
        return values

    def status(self, now):
        age = (None if self.last_scan_received is None else
               max(0.0, float(now) - self.last_scan_received))
        return {"enabled": self.enabled, "revision": self.revision,
                "sensor_age_s": age,
                "sensor_fresh": age is not None and age <= self.sensor_stale_timeout,
                "dynamic_occupied_cells": len(self._occupied),
                "pending_unknown_cells": len(self._expired),
                "confirmed_clear_cells": len(self._cleared)}
