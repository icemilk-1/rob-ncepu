"""共享核心点目标容差：只移动落点，不清理地图、不缩小膨胀半径。"""
import math

import numpy as np
import pytest

from host_ui.app.nav import PointNavigator, plan_path
from host_ui.app.types import GridMap

FREE, OCCUPIED, UNKNOWN = 0, 100, -1


def live_map(extra_unknown=()):
    """3.2 m observed area with unobserved space outside and a west wall."""
    values = np.full((80, 80), UNKNOWN, np.int8)
    values[8:72, 8:72] = FREE
    values[8:72, 8:10] = OCCUPIED
    for x, y in extra_unknown:
        values[y, x] = UNKNOWN
    return GridMap(80, 80, 0.05, (0.0, 0.0, 0.0),
                   (values.astype(np.int16) & 255).astype(np.uint8).tobytes())


def navigator(**config):
    return PointNavigator({"inflate_m": 0.45,
                           "shared_exploration_core_enabled": True,
                           "tolerance_m": 0.30, **config}, {})


POSE = (1.5, 1.5, 0.0)          # cell (30, 30)
GOAL = (2.5, 1.5)               # cell (50, 30), observed free


def test_free_goal_inside_inflation_band_is_relocated_within_tolerance():
    # Unknown cell 0.20 m from the goal inflates over it at 0.45 m.
    grid = live_map([(50, 34)])
    before = bytes(grid.data)
    nav = navigator()
    assert nav.set_goal(*GOAL, None, grid, POSE, 0.0)[0]
    effective = tuple(nav.snapshot().goal[:2])
    assert effective != GOAL
    assert math.dist(effective, GOAL) <= 0.30 + 1e-9
    assert nav.snapshot().path[-1] == pytest.approx(list(effective))
    # Strict semantics are untouched: map content unchanged, and the effective
    # endpoint is a known-free cell outside the 0.45 m mask.
    assert bytes(grid.data) == before
    from navigation_core.exploration_adapters import from_host_grid
    from navigation_core.exploration_grid import blocked_mask
    canonical = from_host_grid(grid)
    x, y = canonical.world_to_index(*effective)
    assert not blocked_mask(canonical, 0.45)[y * canonical.width + x]


def test_occupied_or_unknown_goal_is_never_relocated():
    # Even when the inflation radius is smaller than the snap radius (so a
    # nearby free cell would exist), a goal that is itself occupied or
    # unobserved must not silently move: nothing observed exists to honour.
    for raw in (OCCUPIED, UNKNOWN):
        for inflate in (0.10, 0.45):
            grid = live_map()
            gx, gy = grid.world_to_index(*GOAL)
            grid.set(gx, gy, raw)
            nav = PointNavigator({"inflate_m": inflate,
                                  "shared_exploration_core_enabled": True,
                                  "tolerance_m": 0.30}, {})
            ok, message = nav.set_goal(*GOAL, None, grid, POSE, 0.0)
            assert not ok
            assert message.startswith("shared_core:goal_blocked")
            assert nav.last_goal_diagnosis is not None
            assert nav.last_goal_diagnosis["role"] == "goal"
            assert nav.last_goal_diagnosis["raw_value"] == raw


def test_blocked_goal_snap_relocates_when_operator_enables():
    # 现场操作员批准的有界重瞄：地图残留点遮挡目标格时，仅当显式开启
    # goal_snap_allow_blocked 才允许把落点移到半径内最近的已知空闲格；
    # 最终落点仍必须通过同一份 blocked 掩码（不再断言"绝不移动"）。
    for raw in (OCCUPIED, UNKNOWN):
        grid = live_map()
        gx, gy = grid.world_to_index(*GOAL)
        grid.set(gx, gy, raw)
        nav = navigator(goal_snap_radius_m=0.8, goal_snap_allow_blocked=True)
        ok, message = nav.set_goal(*GOAL, None, grid, POSE, 0.0)
        assert ok, message
        effective = tuple(nav.snapshot().goal[:2])
        assert effective != GOAL
        assert math.dist(effective, GOAL) <= 0.8 + 1e-9
        from navigation_core.exploration_adapters import from_host_grid
        from navigation_core.exploration_grid import blocked_mask
        canonical = from_host_grid(grid)
        x, y = canonical.world_to_index(*effective)
        assert not blocked_mask(canonical, 0.45)[y * canonical.width + x]


def test_goal_snap_respects_configured_radius():
    grid = live_map([(50, 34)])       # nearest clear cell ~0.22 m away
    nav = navigator(tolerance_m=0.10)
    ok, message = nav.set_goal(*GOAL, None, grid, POSE, 0.0)
    assert not ok
    assert "goal_blocked" in message
    # Zero disables the tolerance entirely.
    nav = navigator(goal_snap_radius_m=0.0)
    assert not nav.set_goal(*GOAL, None, grid, POSE, 0.0)[0]


def test_navigator_tracks_effective_endpoint_and_reports_arrival():
    grid = live_map([(50, 34)])
    nav = navigator()
    assert nav.set_goal(*GOAL, None, grid, POSE, 0.0)[0]
    effective = tuple(nav.snapshot().goal[:2])
    command = nav.update(0.04, (effective[0], effective[1], 0.0), grid)
    assert command == (0.0, 0.0)
    assert nav.state == "arrived"


def test_plan_path_goal_snap_is_explicit_for_direct_callers():
    grid = live_map([(50, 34)])
    strict = plan_path(grid, POSE[:2], GOAL, inflate_m=0.45, shared_core=True,
                       goal_snap_m=None)
    assert not strict.ok
    assert strict.reason.startswith("shared_core:goal_blocked")
    assert strict.goal_diagnosis["status"] == "goal_blocked"
    assert strict.goal is None
    relaxed = plan_path(grid, POSE[:2], GOAL, inflate_m=0.45, shared_core=True,
                        goal_snap_m=0.30)
    assert relaxed.ok
    assert relaxed.goal is not None and math.dist(relaxed.goal, GOAL) <= 0.30 + 1e-9