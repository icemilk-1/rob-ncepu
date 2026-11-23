"""Map identity / content-revision helpers for loop-closure rebuilds."""
from __future__ import annotations

import math

from .types import GridMap, wrap_deg


def origin_shift_m(previous: GridMap | None, current: GridMap) -> float:
    if previous is None:
        return 0.0
    dx = float(current.origin[0]) - float(previous.origin[0])
    dy = float(current.origin[1]) - float(previous.origin[1])
    return math.hypot(dx, dy)


def yaw_shift_deg(previous: GridMap | None, current: GridMap) -> float:
    if previous is None:
        return 0.0
    return abs(wrap_deg(float(current.origin[2]) - float(previous.origin[2])))


def is_significant_correction(
    previous: GridMap | None,
    current: GridMap,
    *,
    origin_thresh_m: float = 0.15,
    yaw_thresh_deg: float = 5.0,
) -> bool:
    """True when an explicit rebuild / loop-closure map should stop tracking.

    Ordinary octomap growth (empty identity, revision 0) is not a correction.
    """
    if previous is None:
        return False
    prev_rev = int(getattr(previous, "content_revision", 0) or 0)
    cur_rev = int(getattr(current, "content_revision", 0) or 0)
    prev_id = str(getattr(previous, "map_identity", "") or "")
    cur_id = str(getattr(current, "map_identity", "") or "")
    if not cur_id and cur_rev <= 0:
        return False
    identity_changed = bool(cur_id) and bool(prev_id) and cur_id != prev_id
    revision_bumped = cur_rev > prev_rev
    shifted = (origin_shift_m(previous, current) >= origin_thresh_m
               or yaw_shift_deg(previous, current) >= yaw_thresh_deg)
    return bool(identity_changed or revision_bumped or (shifted and cur_rev > 0))


def attach_identity(grid: GridMap, *, content_revision: int | None = None,
                    map_identity: str | None = None,
                    session_id: int | None = None) -> GridMap:
    if content_revision is not None:
        grid.content_revision = int(content_revision)
    if map_identity is not None:
        grid.map_identity = str(map_identity)
    if session_id is not None:
        grid.session_id = int(session_id)
    return grid
