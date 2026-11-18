"""Host execution-chain checks for the opt-in MuJoCo planner adapter."""
import math

import pytest

from host_ui.app.nav import PointNavigator, _build_blocked, _line_of_sight, plan_path
from host_ui.app.types import GridMap


def open_grid(width=80, height=80, resolution=.05, origin=(-2., -2., 0.)):
    return GridMap(width, height, resolution, origin, bytes(width * height))


def candidate_nav(**cfg):
    return PointNavigator({"exploration_controller": "sim_ported", "inflate_m": .45,
                           **cfg}, {})


@pytest.mark.parametrize("value", [100, -1])
def test_sim_ported_rejects_near_obstacle_or_unknown_without_clearing(value):
    grid = open_grid()
    start = grid.cell_center(40, 40)
    goal = grid.cell_center(65, 40)
    grid.set(47, 40, value)  # .35 m away, inside the unchanged .45 m envelope.
    before = bytes(grid.data)
    result = plan_path(grid, start, goal, inflate_m=.45,
                       exploration_controller="sim_ported")
    assert not result.ok
    assert "start_blocked" in result.reason
    assert bytes(grid.data) == before


@pytest.mark.parametrize("origin", [(-2., -2., 0.), (-2., -2., 37.)])
def test_sim_ported_valid_route_preserves_requested_world_endpoints(origin):
    grid = open_grid(origin=origin)
    start, goal = grid.cell_center(20, 30), grid.cell_center(60, 30)
    nav = candidate_nav()
    ok, message = nav.set_goal(*goal, None, grid, (*start, origin[2]), 0.)
    assert ok, message
    result = plan_path(grid, start, goal, inflate_m=.45,
                       exploration_controller="sim_ported")
    assert result.path[0] == pytest.approx(start)
    assert result.path[-1] == pytest.approx(goal)
    snapshot = nav.snapshot()
    # The existing Host wire snapshot intentionally rounds metres to 3 decimals.
    assert snapshot.path[0] == pytest.approx(start, abs=.0005)
    assert snapshot.path[-1] == pytest.approx(goal, abs=.0005)
    command = nav.update(.04, (*start, origin[2]), grid)
    assert command is not None
    assert command[0] > 0.
    assert command[1] == pytest.approx(0., abs=1e-8)


def test_sim_ported_does_not_snap_blocked_goal_to_neighbour():
    grid = open_grid()
    start, goal = grid.cell_center(20, 40), grid.cell_center(60, 40)
    grid.set(60, 40, 100)
    result = plan_path(grid, start, goal, inflate_m=0.,
                       exploration_controller="sim_ported")
    assert not result.ok
    assert result.path == []


def test_sim_ported_unknown_barrier_has_no_frontier_fallback_for_manual_goal():
    grid = open_grid()
    for row in range(grid.height):
        grid.set(40, row, -1)
    start, goal = grid.cell_center(20, 40), grid.cell_center(60, 40)
    result = plan_path(grid, start, goal, inflate_m=.45,
                       exploration_controller="sim_ported")
    assert not result.ok
    assert result.path == []


def test_sim_ported_same_hard_mask_as_host_and_corner_side_cells_remain_blocked():
    grid = open_grid(30, 30, .1, (0., 0., 0.))
    grid.set(15, 15, 100)
    grid.set(4, 4, -1)
    nav = candidate_nav(inflate_m=.45)
    blocked = nav._blocked_for(grid)
    assert bytes(blocked) == bytes(_build_blocked(grid, .45, False)[0])
    corners = open_grid(5, 5, 1., (0., 0., 0.))
    corners.set(1, 0, 100)
    nav = candidate_nav(inflate_m=0.)
    blocked = nav._blocked_for(corners)
    assert not nav._visible(corners, blocked, (.5, .5), (1.5, 1.5))


def test_sim_ported_does_not_reject_open_los_when_dda_endpoint_rounds_near_corner():
    grid = open_grid(140, 140, .05, (-3.5, -3.5, 0.))
    a, b = (.35, 0.), (1., .3)
    nav = candidate_nav()
    blocked = nav._blocked_for(grid)
    # Retain the reproducible baseline geometry result; the candidate uses the
    # bounded shared supercover traversal at the same .45 m radius.
    assert not _line_of_sight(grid, blocked, a, b)
    assert nav._visible(grid, blocked, a, b)


def test_backend_switch_invalidates_cached_grid_and_legacy_remains_default():
    grid = open_grid()
    nav = PointNavigator({"inflate_m": .45}, {})
    original = nav._blocked_for(grid)
    original_signature = nav._grid_signature
    assert nav._shared_grid is None
    nav.update_config({"inflate_m": .45, "exploration_controller": "sim_ported"}, {})
    updated = nav._blocked_for(grid)
    assert bytes(updated) == bytes(original)
    assert nav._grid_signature != original_signature
    assert nav._shared_grid is not None
    nav.update_config({"inflate_m": .45}, {})
    nav._blocked_for(grid)
    assert nav._shared_grid is None
    start, goal = grid.cell_center(20, 40), grid.cell_center(60, 40)
    default = plan_path(grid, start, goal, inflate_m=.45)
    explicit = plan_path(grid, start, goal, inflate_m=.45, exploration_controller="legacy")
    assert default.as_dict() == explicit.as_dict()
    assert default.path == explicit.path


def test_sim_ported_replan_stops_when_map_blocks_remaining_route():
    grid = open_grid()
    start, goal = grid.cell_center(20, 40), grid.cell_center(60, 40)
    nav = candidate_nav()
    assert nav.set_goal(*goal, None, grid, (*start, 0.), 0.)[0]
    for row in range(grid.height):
        grid.set(40, row, 100)
    command = nav.update(.04, (*start, 0.), grid)
    assert command == (0., 0.)
    assert nav.snapshot().state == "blocked"


@pytest.mark.parametrize("goal", [(math.nan, 0.), (math.inf, 0.), (1e6, 0.)])
def test_sim_ported_invalid_or_outside_goal_is_rejected(goal):
    assert not plan_path(open_grid(), (0., 0.), goal,
                         exploration_controller="sim_ported").ok
