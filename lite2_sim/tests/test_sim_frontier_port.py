"""Native planner parity and strict Host map adaptation regressions."""
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'controllers/sensor_capture'))

from host_ui.app.types import GridMap
from navigation_core.planner import plan_grid
from navigation_core.sim_frontier_port import SimPortedGrid, SimPortedExplorationPlanner


def world():
    grid = GridMap(70, 70, .1, (-3.5, -3.5, 25.))
    for y in range(10, 60):
        for x in range(10, 60):
            grid.set(x, y, 0)
    return grid


def test_host_frontier_uses_native_planner_decision_on_same_input():
    grid = world()
    start = grid.cell_center(35, 35)
    adapter = SimPortedGrid(grid, .45)
    adapter.frontier_heading_rad = math.radians(25.)
    native = plan_grid(adapter, start, None, .45, .7)
    host = SimPortedExplorationPlanner({'inflate_m': .45})
    target = host.next_goal(grid, (*start, 25.), 10.)
    assert target == pytest.approx(native.target_xy)
    assert host.last_plan.status == native.status


def test_unknown_and_occupied_keep_same_safety_envelope():
    for value in (-1, 100):
        grid = world()
        grid.set(38, 35, value)
        start = grid.cell_center(35, 35)
        planner = SimPortedExplorationPlanner({'inflate_m': .45})
        assert planner.next_goal(grid, (*start, 25.), 10.) is None
        assert planner.last_plan.status == 'start_blocked'


def test_failed_target_expires_and_is_reconsidered():
    grid = world()
    pose = (*grid.cell_center(35, 35), 25.)
    planner = SimPortedExplorationPlanner({'blacklist_ttl_s': 5.})
    first = planner.next_goal(grid, pose, 10.)
    assert first is not None
    planner.blacklist(*first, 'navigation_failed', 10.)
    second = planner.next_goal(grid, pose, 11.)
    assert second is not None
    assert math.dist(first, second) > .3
    assert planner.stats()['blacklisted'] == 1
    planner.next_goal(grid, pose, 16.)
    assert planner.stats()['blacklisted'] == 0


def test_new_obstacle_invalidates_retained_goal_and_map_session_resets_memory():
    grid = world()
    pose = (*grid.cell_center(35, 35), 25.)
    planner = SimPortedExplorationPlanner({'goal_hold_s': 20.})
    first = planner.next_goal(grid, pose, 10.)
    assert planner.next_goal(grid, pose, 11.) == first
    assert planner.stats()['decision_reason'] == 'goal_retained'
    x, y = grid.world_to_index(*first)
    grid.set(x, y, 100)
    second = planner.next_goal(grid, pose, 12.)
    assert second != first
    planner.blacklist(*second, 'failed', 12.)
    grid.session_id += 1
    planner.next_goal(grid, pose, 13.)
    assert planner.stats()['blacklisted'] == 0


def test_localization_loss_clears_target_and_has_no_recovery_command():
    grid = world()
    planner = SimPortedExplorationPlanner()
    pose = (*grid.cell_center(35, 35), 25.)
    assert planner.next_goal(grid, pose, 10.) is not None
    assert planner.next_goal(grid, None, 11.) is None
    assert planner.last_plan.status == 'localization_lost'
    assert planner.last_decision['path'] == []
