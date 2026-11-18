"""Frontier selection must use the same reachable space as the navigation planner."""
import math

import pytest

from host_ui.app.explore import ExplorationPlanner, find_frontiers
from host_ui.app.nav import plan_path
from host_ui.app.types import GridMap


def test_nearest_cell_fallback_finds_side_observation_without_erasing_map():
    grid = GridMap(30, 30, 0.1, data=bytes(900))
    blocked = bytearray([1] * 900)
    blocked[14 * 30 + 10] = 0
    explorer = ExplorationPlanner({"max_backoff_m": 0.6})
    before = bytes(grid.data)
    goal = explorer._backoff_goal(grid, grid.cell_center(10, 10),
                                  grid.cell_center(20, 10), blocked)
    assert goal == grid.cell_center(10, 14)
    assert bytes(grid.data) == before
    grid.set(10, 10, -1)
    assert explorer._backoff_goal(grid, grid.cell_center(10, 10),
                                 grid.cell_center(20, 10), blocked) is None


def occupied_grid(width=80, height=50, origin=(0.0, 0.0, 0.0)):
    return GridMap(width, height, 0.1, origin=origin,
                   data=bytes([100]) * (width * height))


def free_rectangle(grid, x0, y0, x1, y1):
    for y in range(y0, y1 + 1):
        for x in range(x0, x1 + 1):
            grid.set(x, y, 0)


@pytest.mark.parametrize("origin", [(0.0, 0.0, 0.0), (-3.0, 2.0, 37.0)])
def test_nearer_frontier_across_wall_does_not_hide_reachable_frontier(origin):
    grid = occupied_grid(origin=origin)
    free_rectangle(grid, 5, 5, 35, 35)
    free_rectangle(grid, 45, 5, 75, 35)
    for y in range(5, 36):
        for x in (*range(0, 5), *range(40, 45)):
            grid.set(x, y, -1)
    start = grid.cell_center(34, 20)
    frontiers = find_frontiers(grid)
    closest = min(frontiers, key=lambda f: math.dist(start, f.centroid))
    assert not plan_path(grid, start, closest.centroid, inflate_m=0).ok

    explorer = ExplorationPlanner({"inflate_m": 0, "gain_weight": 0})
    goal = explorer.next_goal(grid, start, 0)
    assert goal is not None
    assert goal != pytest.approx(closest.centroid)
    assert plan_path(grid, start, goal, inflate_m=0).ok
    assert explorer.stats()["blacklisted"] == 0


@pytest.mark.parametrize("inflate", [0.0, 0.15])
def test_only_disconnected_frontier_is_reported_as_no_candidate(inflate):
    grid = occupied_grid()
    free_rectangle(grid, 5, 5, 35, 35)
    free_rectangle(grid, 45, 5, 75, 35)
    for x in range(45, 76):
        grid.set(x, 36, -1)
    explorer = ExplorationPlanner({"inflate_m": inflate})
    assert explorer.next_goal(grid, grid.cell_center(20, 20), 0) is None
    assert explorer.stats()["raw_frontiers"] == 1
    assert explorer.stats()["decision_reason"] == "no_candidates"
    assert explorer.stats()["blacklisted"] == 0


def test_diagonal_touch_is_not_a_reachable_connection():
    grid = occupied_grid(5, 5)
    grid.set(1, 1, 0)
    grid.set(2, 2, 0)
    grid.set(3, 3, -1)
    explorer = ExplorationPlanner({"inflate_m": 0, "min_frontier_cells": 1})
    start = grid.cell_center(1, 1)
    assert find_frontiers(grid)[0].anchor_cell == (2, 2)
    assert explorer.next_goal(grid, start, 0) is None
    assert not plan_path(grid, start, grid.cell_center(2, 2), inflate_m=0).ok


def test_raw_free_connection_closed_by_inflation_is_not_reachable():
    grid = occupied_grid()
    free_rectangle(grid, 5, 10, 25, 35)
    free_rectangle(grid, 35, 10, 55, 35)
    free_rectangle(grid, 26, 20, 34, 20)
    for x in range(45, 56):
        grid.set(x, 36, -1)
    start = grid.cell_center(15, 20)
    explorer = ExplorationPlanner({"inflate_m": 0.15, "max_backoff_m": 1.0})
    frontier = find_frontiers(grid)[0]
    candidate = explorer._backoff_goal(grid, frontier.centroid, start)
    assert candidate is not None
    assert plan_path(grid, start, candidate, inflate_m=0).ok
    assert not plan_path(grid, start, candidate, inflate_m=0.15).ok
    assert explorer.next_goal(grid, start, 0) is None
    assert explorer.stats()["decision_reason"] == "no_candidates"


def test_path_cost_prefers_clear_route_over_nearer_goal_behind_detour():
    grid = occupied_grid(70, 50)
    free_rectangle(grid, 1, 1, 68, 48)
    for y in range(1, 43):
        grid.set(20, y, 100)
    grid.set(26, 30, -1)
    grid.set(10, 5, -1)
    start = grid.cell_center(10, 30)
    frontiers = find_frontiers(grid)
    near, far = sorted(frontiers, key=lambda f: math.dist(start, f.centroid))
    assert near.gain == far.gain == 1
    explorer = ExplorationPlanner({"inflate_m": 0, "min_frontier_cells": 1,
                                   "gain_weight": 0})
    goal = explorer.next_goal(grid, start, 0)
    assert goal == pytest.approx(far.centroid)
    assert plan_path(grid, start, goal, inflate_m=0).ok


@pytest.mark.parametrize("start", [(-1.0, 0.0), (0.05, 0.05)])
def test_outside_or_occupied_start_never_returns_a_goal(start):
    grid = occupied_grid(30, 30)
    free_rectangle(grid, 10, 10, 20, 20)
    grid.set(15, 21, -1)
    explorer = ExplorationPlanner({"inflate_m": 0, "min_frontier_cells": 1})
    assert explorer.next_goal(grid, start, 0) is None
    assert explorer.stats()["decision_reason"] == "no_candidates"
