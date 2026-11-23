"""Short-trajectory detour selection against synthetic obstacle observations."""
import math

from host_ui.app.nav import PointNavigator
from host_ui.app.types import GridMap


def _navigator():
    grid = GridMap(80, 60, .05, (-2., -1.5, 0.), data=bytes(4800), name="map")
    limits = {"max_forward_m_s": .3, "max_yaw_rad_s": .8}
    nav = PointNavigator({"enabled": True, "shared_exploration_core_enabled": True,
                          "inflate_m": .45, "max_speed_m_s": .3,
                          "max_yaw_rad_s": .8, "tolerance_m": .15,
                          "stuck_timeout_s": 8., "detour_horizon_s": 3.,
                          "blocked_wait_s": 3.}, limits)
    return nav, grid


def test_box_ahead_triggers_a_safe_detour():
    nav, grid = _navigator()
    assert nav.set_goal(1.5, 0., None, grid, (0., 0., 0.), 0.)[0]
    nav.ingest_obstacles({"points": [{"x": 1., "y": 0., "height_m": .4}]}, 0.)
    command = nav.update(.1, (0., 0., 0.), grid)
    assert command is not None and command[0] > 0.
    assert abs(command[1]) > .05
    assert nav._arc_clear(.1, grid, nav._blocked_for(grid), (0., 0., 0.),
                          command[0], command[1])


def test_person_ahead_stops_first_then_resumes():
    nav, grid = _navigator()
    assert nav.set_goal(1.5, 0., None, grid, (0., 0., 0.), 0.)[0]
    nav.ingest_obstacles({"points": [{"x": .8, "y": 0., "height_m": 1.7,
                                      "kind": "person"}]}, 0.)
    assert nav.update(.1, (0., 0., 0.), grid) == (0., 0.)
    assert nav.update(1.5, (0., 0., 0.), grid) == (0., 0.)
    command = nav.update(5.0, (0., 0., 0.), grid)
    assert command is not None and command[0] > 0.


def test_wall_without_safe_arc_waits_then_switches_frontier():
    nav, grid = _navigator()
    assert nav.set_goal(1.5, 0., None, grid, (0., 0., 0.), 0.)[0]
    points = [{"x": .55 * math.cos(2 * math.pi * index / 72),
               "y": .55 * math.sin(2 * math.pi * index / 72),
               "height_m": .4} for index in range(72)]
    nav.ingest_obstacles({"points": points}, 0.)
    assert nav.update(.1, (0., 0., 0.), grid) == (0., 0.)
    assert nav.update(1.0, (0., 0., 0.), grid) == (0., 0.)
    nav.update(3.2, (0., 0., 0.), grid)
    assert nav.state == "blocked"
