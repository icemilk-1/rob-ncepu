import socket

from host_ui.app.config import Config
from host_ui.app.navigation_shadow import evaluate_shadow
from host_ui.app.node import HostNode
from host_ui.app.types import Frame, GridMap


def inputs():
    grid = GridMap(80, 80, .1, (-4., -4., 0.))
    for y in range(10, 70):
        for x in range(10, 70):
            grid.set(x, y, 0)
    frame = Frame('test', 10., (.05, .05, 0.), (0., 0., 0.), basic=6)
    runtime = dict(link_up=True, armed=False, mode_confirmed=False,
                   operator_alive=True, estop=False, posture_action=None,
                   localization_valid=True, map_valid=True)
    return grid, frame, runtime


def test_shadow_plans_without_network_or_mutating_inputs(monkeypatch):
    grid, frame, runtime = inputs()
    before = bytes(grid.data)
    def forbidden(*args, **kwargs):
        raise AssertionError('Shadow attempted network access')
    monkeypatch.setattr(socket, 'socket', forbidden)
    result = evaluate_shadow(grid, (.05, .05, 0.), Config().to_dict(), frame,
                             10., runtime_state=runtime)
    assert result['motion_output_enabled'] is False
    assert result['would_send'] == [0., 0.]
    assert result['controllers']['sim_ported']['planning_status'] == 'planned'
    for branch in result['controllers'].values():
        assert branch['would_send'] == [0., 0.]
        assert branch['would_be_command'] == [0., 0.]
        assert 'not_armed' in branch['execution_gate']['rejections']
    assert bytes(grid.data) == before


def test_shadow_rejects_blocked_start_and_invalid_localization():
    grid, frame, runtime = inputs()
    grid.set(42, 40, 100)
    result = evaluate_shadow(grid, (.05, .05, 0.), Config().to_dict(), frame,
                             10., runtime_state=runtime)
    assert all(b['planning_status'] == 'start_blocked'
               for b in result['controllers'].values())
    runtime['localization_valid'] = False
    result = evaluate_shadow(grid, None, Config().to_dict(), frame,
                             10., runtime_state=runtime)
    assert result['input_status'] == 'invalid_localization'


def test_config_switch_preserves_safety_and_rejects_active_switch():
    from host_ui.app.server import create_app
    app = create_app(Config({'map': {'demo': False}}), auto_connect=False)
    node = HostNode(Config({'map': {'demo': False}}))
    app.state.node = node
    endpoint = next(r.endpoint for r in app.routes if getattr(r, 'path', '') == '/api/config'
                    and 'POST' in getattr(r, 'methods', set()))
    before = {k: node.config.get(k).copy() for k in ('limits', 'safety', 'nav')}
    assert endpoint({'explore': {'exploration_controller': 'sim_ported'}})['ok']
    assert node.nav.nav['exploration_controller'] == 'sim_ported'
    assert {k: node.config.get(k) for k in before} == before
    node.exploration_state['state'] = 'active'
    assert not endpoint({'explore': {'exploration_controller': 'legacy'}})['ok']
