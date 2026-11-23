"""Rolling local cost map fed by real-time obstacle observations.

The map keeps low obstacles (table legs, boxes) instead of filtering them for a
cleaner global map: an observation point is inflated by the configured radius
and expires after its TTL. Nothing here commands motion; the navigator decides
whether a short trajectory is safe.
"""
from __future__ import annotations

import math
import threading
import time


class LocalCostMap:
    """World-anchored occupancy of recent observations, queried per cell."""

    def __init__(self, resolution: float = .05, inflation_m: float = .45,
                 default_ttl_s: float = 6.0, person_ttl_s: float = 3.0,
                 min_height_m: float = .12) -> None:
        self.resolution = max(1e-3, float(resolution))
        self.inflation_m = max(0.0, float(inflation_m))
        self.default_ttl_s = max(.4, float(default_ttl_s))
        self.person_ttl_s = max(.4, float(person_ttl_s))
        self.min_height_m = float(min_height_m)
        self._lock = threading.RLock()
        self._cells: dict[tuple[int, int], float] = {}
        self._people: list[dict] = []
        self._invalid = 0
        self._last_ingest_s: float | None = None
        self._last_prune_s = 0.0
        self._offsets = self._disk_offsets()

    def _disk_offsets(self) -> list[tuple[int, int]]:
        radius = int(math.ceil(self.inflation_m / self.resolution))
        limit = (self.inflation_m / self.resolution) ** 2 + 1e-9
        return [(dx, dy) for dx in range(-radius, radius + 1)
                for dy in range(-radius, radius + 1)
                if dx * dx + dy * dy <= limit]

    def _cell(self, x: float, y: float) -> tuple[int, int]:
        return (int(math.floor(x / self.resolution)), int(math.floor(y / self.resolution)))

    def ingest(self, payload: dict | None, now: float | None = None) -> int:
        """Add observation points; invalid entries are counted, never raised."""
        now = time.monotonic() if now is None else float(now)
        points = payload.get("points") if isinstance(payload, dict) else None
        if not isinstance(points, list):
            with self._lock:
                self._invalid += 1
            return 0
        accepted = 0
        with self._lock:
            for point in points:
                if not isinstance(point, dict):
                    self._invalid += 1
                    continue
                try:
                    x, y = float(point["x"]), float(point["y"])
                except (KeyError, TypeError, ValueError):
                    self._invalid += 1
                    continue
                if not (math.isfinite(x) and math.isfinite(y)):
                    self._invalid += 1
                    continue
                height = point.get("height_m")
                if height is not None:
                    try:
                        height = float(height)
                    except (TypeError, ValueError):
                        self._invalid += 1
                        continue
                    if not math.isfinite(height) or height < self.min_height_m:
                        continue
                kind = str(point.get("kind") or point.get("label") or "obstacle").lower()
                ttl = self.person_ttl_s if kind == "person" else self.default_ttl_s
                try:
                    ttl = max(.4, float(point.get("ttl_s") or ttl))
                except (TypeError, ValueError):
                    self._invalid += 1
                    continue
                expires = now + ttl
                ix, iy = self._cell(x, y)
                for dx, dy in self._offsets:
                    key = (ix + dx, iy + dy)
                    if expires > self._cells.get(key, 0.0):
                        self._cells[key] = expires
                if kind == "person":
                    self._people.append(dict(x=x, y=y, expires=expires))
                accepted += 1
            self._last_ingest_s = now
            self._prune_locked(now)
        return accepted

    def _prune_locked(self, now: float) -> None:
        if now - self._last_prune_s < .5 and len(self._cells) < 20000:
            return
        self._last_prune_s = now
        expired = [key for key, expires in self._cells.items() if expires < now]
        for key in expired:
            del self._cells[key]
        self._people = [person for person in self._people if person["expires"] >= now]

    def blocked(self, x: float, y: float, now: float | None = None) -> bool:
        now = time.monotonic() if now is None else float(now)
        with self._lock:
            expires = self._cells.get(self._cell(x, y))
        return expires is not None and expires >= now

    def person_near(self, pose: tuple[float, float, float], now: float | None = None,
                    radius_m: float = 1.2, forward_m: float = 0.6) -> dict | None:
        """Return an unexpired person observation in front of the robot."""
        now = time.monotonic() if now is None else float(now)
        x, y = float(pose[0]), float(pose[1])
        yaw = math.radians(float(pose[2]))
        heading = (math.cos(yaw), math.sin(yaw))
        with self._lock:
            for person in self._people:
                if person["expires"] < now:
                    continue
                dx, dy = person["x"] - x, person["y"] - y
                distance = math.hypot(dx, dy)
                if distance > float(radius_m):
                    continue
                if dx * heading[0] + dy * heading[1] <= 0.0:
                    continue
                if distance > float(forward_m) and distance > radius_m:
                    continue
                return dict(person)
        return None

    def active(self, now: float | None = None) -> bool:
        now = time.monotonic() if now is None else float(now)
        with self._lock:
            self._prune_locked(now)
            return bool(self._cells or self._people)

    def snapshot(self, now: float | None = None) -> dict:
        now = time.monotonic() if now is None else float(now)
        with self._lock:
            self._prune_locked(now)
            return dict(cells=len(self._cells), people=len(self._people),
                        invalid=self._invalid, inflation_m=self.inflation_m,
                        last_ingest_age_s=(None if self._last_ingest_s is None
                                           else round(now - self._last_ingest_s, 3)))

    def clear(self) -> None:
        with self._lock:
            self._cells.clear()
            self._people.clear()
            self._invalid = 0
            self._last_ingest_s = None