"""Exercise actual frontier choices across arrival and observation updates."""
import math

from host_ui.app.explore import ExplorationPlanner
from host_ui.app.types import GridMap


def room_grid():
    grid = GridMap(80, 60, 0.05)
    for y in range(10, 50):
        for x in range(10, 70):
            grid.set(x, y, 0)
    return grid


def test_arrival_excludes_same_target_until_local_new_known_area_is_sufficient():
    grid = room_grid()
    explorer = ExplorationPlanner({"min_goal_distance_m": 0.0})
    start = grid.cell_center(39, 29)
    goal = explorer.next_goal(grid, start, 0)
    assert goal is not None
    assert explorer.mark_visited(*goal, grid)

    # At arrival the old planner selected this exact same point indefinitely.
    assert explorer.next_goal(grid, goal, 1) is None
    assert explorer.stats()["decision_reason"] == "waiting_for_map"
    assert explorer.stats()["visited"] == 1

    # ROS replaces the GridMap object on every message; duplicates are not progress.
    duplicate = GridMap(grid.width, grid.height, grid.resolution,
                        origin=grid.origin, data=grid.data, name=grid.name)
    assert explorer.next_goal(duplicate, goal, 2) is None
    assert explorer.stats()["decision_reason"] == "waiting_for_map"

    # Single-cell unknown/known noise does not invalidate the local arrival.
    grid.set(39, 9, 0)
    assert explorer.next_goal(grid, goal, 3) is None
    assert explorer.stats()["visited"] == 1

    # 8 newly known 5 cm cells = 0.02 m² in this goal's neighbourhood.
    for x in range(39, 47):
        grid.set(x, 9, 0)
    assert explorer.next_goal(grid, goal, 4) is not None
    assert explorer.stats()["visited"] == 0


def test_visited_candidate_does_not_hide_another_observation_target():
    grid = GridMap(100, 60, 0.05)
    # Two open doorways on one connected known room.
    for y in range(10, 50):
        for x in range(10, 90):
            grid.set(x, y, 0)
    for x in range(9, 91):
        grid.set(x, 9, 100)
        grid.set(x, 50, 100)
    for y in range(9, 51):
        grid.set(9, y, 100)
        grid.set(90, y, 100)
    for x in (*range(20, 35), *range(65, 80)):
        grid.set(x, 50, 0)
    explorer = ExplorationPlanner({"min_goal_distance_m": 0.0})
    start = grid.cell_center(49, 29)
    first = explorer.next_goal(grid, start, 0)
    assert first is not None
    assert explorer.mark_visited(*first, grid)
    second = explorer.next_goal(grid, start, 1)
    assert second is not None
    assert math.dist(first, second) > explorer.cfg["blacklist_radius_m"]
    assert explorer.stats()["decision_reason"] == "goal_selected"


def test_no_candidates_is_distinct_from_no_frontiers():
    grid = room_grid()
    explorer = ExplorationPlanner({"max_backoff_m": 0.05})
    assert explorer.next_goal(grid, grid.cell_center(39, 29), 0) is None
    assert explorer.stats()["raw_frontiers"] == 1
    assert explorer.stats()["decision_reason"] == "no_candidates"

    known = GridMap(40, 40, 0.05, data=bytes(40 * 40))
    assert explorer.next_goal(known, (1, 1), 1) is None
    assert explorer.stats()["raw_frontiers"] == 0
    assert explorer.stats()["decision_reason"] == "no_frontiers"


def test_small_frontier_filtered_out_is_not_reported_as_absent():
    grid = GridMap(40, 40, 0.05)
    grid.set(10, 10, 0)
    explorer = ExplorationPlanner({"min_goal_distance_m": 0.0})
    assert explorer.next_goal(grid, (0.525, 0.525), 0) is None
    assert explorer.stats()["frontiers"] == 0
    assert explorer.stats()["raw_frontiers"] == 1
    assert explorer.stats()["decision_reason"] == "no_candidates"


def test_reset_clears_visited_points_and_rejects_invalid_arrivals():
    grid = room_grid()
    explorer = ExplorationPlanner({"min_goal_distance_m": 0.0})
    start = grid.cell_center(39, 29)
    goal = explorer.next_goal(grid, start, 0)
    assert goal is not None
    assert not explorer.mark_visited(float("nan"), goal[1], grid)
    assert not explorer.mark_visited("bad", goal[1], grid)
    assert explorer.stats()["visited"] == 0
    assert explorer.mark_visited(*goal, grid)
    explorer.reset()
    assert explorer.stats()["visited"] == 0
    assert explorer.next_goal(grid, goal, 1) is not None


def test_far_observations_and_known_cell_probability_noise_keep_arrival_memory():
    grid = room_grid()
    explorer = ExplorationPlanner({"min_goal_distance_m": 0.0})
    start = grid.cell_center(39, 29)
    goal = explorer.next_goal(grid, start, 0)
    explorer.mark_visited(*goal, grid)
    # New observations on the opposite boundary, and local probability changes
    # in already known cells, must not make the same visited goal eligible.
    for x in range(20, 60):
        grid.set(x, 50, 0)
    gx, gy = grid.world_to_index(*goal)
    grid.set(gx, gy, 20)
    explorer.next_goal(grid, goal, 1)
    assert explorer.stats()["visited"] == 1
    assert explorer.next_goal(grid, goal, 2) != goal


def test_map_expansion_and_origin_shift_preserve_world_arrival_memory():
    grid = room_grid()
    explorer = ExplorationPlanner({"min_goal_distance_m": 0.0})
    start = grid.cell_center(39, 29)
    goal = explorer.next_goal(grid, start, 0)
    explorer.mark_visited(*goal, grid)
    expanded = GridMap(100, 70, grid.resolution, origin=(-0.5, -0.25, 0))
    for y in range(grid.height):
        for x in range(grid.width):
            expanded.set(x + 10, y + 5, grid.at(x, y))
    assert explorer.next_goal(expanded, goal, 1) is None
    assert explorer.stats()["visited"] == 1


def test_local_observation_releases_only_relevant_visited_point():
    grid = room_grid()
    explorer = ExplorationPlanner({"min_goal_distance_m": 0.0})
    first = grid.cell_center(20, 16)
    second = grid.cell_center(60, 43)
    explorer.mark_visited(*first, grid)
    explorer.mark_visited(*second, grid)
    for x in range(18, 26):
        grid.set(x, 9, 0)
    explorer.next_goal(grid, grid.cell_center(39, 29), 1)
    assert explorer.stats()["visited"] == 1
    assert explorer._visited == [second]


def test_explicit_mapping_session_or_frame_change_clears_visited_memory():
    grid = room_grid()
    grid.session_id = "mapping A"
    explorer = ExplorationPlanner({"min_goal_distance_m": 0.0})
    goal = explorer.next_goal(grid, grid.cell_center(39, 29), 0)
    explorer.mark_visited(*goal, grid)
    grid.session_id = "mapping B"
    explorer.next_goal(grid, goal, 1)
    assert explorer.stats()["visited"] == 0
    explorer.mark_visited(*goal, grid)
    grid.name = "another map frame"
    explorer.next_goal(grid, goal, 2)
    assert explorer.stats()["visited"] == 0


def test_resolution_change_preserves_equivalent_world_arrival_memory():
    grid = room_grid()
    explorer = ExplorationPlanner({"min_goal_distance_m": 0.0})
    goal = explorer.next_goal(grid, grid.cell_center(39, 29), 0)
    explorer.mark_visited(*goal, grid)
    refined = GridMap(grid.width * 2, grid.height * 2, grid.resolution / 2)
    for y in range(refined.height):
        for x in range(refined.width):
            refined.set(x, y, grid.at(x // 2, y // 2))
    explorer.next_goal(refined, goal, 1)
    assert explorer.stats()["visited"] == 1
