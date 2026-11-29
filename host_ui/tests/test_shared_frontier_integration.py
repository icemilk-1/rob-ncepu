import time
from host_ui.app.config import Config
from host_ui.app.node import HostNode
from host_ui.app.types import Frame,GridMap
from host_ui.tests.test_node import FakeTransport
from navigation_core.exploration_adapters import HostExplorationAdapter


def make_shared():
    cfg=Config({'map':{'demo':False},'explore':{'shared_core_enabled':True,'min_frontier_cells':3,
        'min_goal_distance_m':.5,'max_backoff_m':.6},'safety':{'require_operator':False}})
    node=HostNode(cfg);transport=FakeTransport();transport.armed=True;node.transport=transport
    import numpy as np
    a=np.full((80,80),255,np.uint8);a[15:65,15:65]=0
    world=GridMap(80,80,.1,(-4.,-4.,0.),a.tobytes());node.load_map(world)
    node._on_frame(Frame('fake',time.monotonic(),(.05,.05,0.),(0.,0.,0.),basic=6))
    return node,transport,world


def test_host_shared_explorer_plans_only_through_existing_nav_and_safety():
    node,transport,world=make_shared()
    assert isinstance(node.explorer,HostExplorationAdapter)
    assert node.nav.nav['shared_exploration_core_enabled'] is True
    assert node.explorer.core.cfg['inflate_m']==node.config.get('nav.inflate_m')==.45
    assert node.start_exploration()[0]
    node.tick()
    assert node._exploration_goal is not None
    assert node.nav.state=='following'
    assert abs(transport.last_command[0])<=node.config.get('limits.max_forward_m_s')
    node.stop_exploration()
    node.tick()
    assert transport.last_command==(0.,0.)


def test_shared_explorer_keeps_active_route_until_navigation_finishes(monkeypatch):
    node, transport, world = make_shared()
    assert node.start_exploration()[0]
    now = time.monotonic()
    node.tick(now)
    goal = node._exploration_goal
    assert goal is not None
    def unexpected_reselection(*args, **kwargs):
        raise AssertionError('Active route must not be replaced by frontier scoring')
    monkeypatch.setattr(node.explorer, 'step', unexpected_reselection)
    node._shared_frontier_tick(now + 1., node.map_pose())
    assert node._exploration_goal == goal
    assert node.nav.state == 'following'


def test_shared_blocked_start_waits_for_new_map_without_recovery_velocity():
    node,transport,world=make_shared();gx,gy=world.world_to_index(.05,.05);world.set(gx+2,gy,100)
    assert node.start_exploration()[0]
    node.tick()
    assert node.exploration_state['state']=='waiting_for_map_clearance'
    assert transport.last_command==(0.,0.)
    assert node.explorer.core.last_decision['status']=='start_blocked'


def test_shared_blocked_start_recovers_only_after_new_clear_map():
    node,transport,world=make_shared()
    gx,gy=world.world_to_index(.05,.05);world.set(gx+2,gy,100)
    assert node.start_exploration()[0]
    node.tick()
    assert node.exploration_state['state']=='waiting_for_map_clearance'
    world.set(gx+2,gy,0)
    node._on_map(world)
    node.tick(time.monotonic()+2.0)
    assert node.exploration_state['state']=='active'
    assert node._exploration_goal is not None
    assert node.nav.state=='following'
    assert abs(transport.last_command[0])<=node.config.get('limits.max_forward_m_s')


def test_shared_blocked_start_retry_budget_is_bounded_across_map_revisions():
    node,transport,world=make_shared()
    gx,gy=world.world_to_index(.05,.05);world.set(gx+2,gy,100)
    assert node.start_exploration()[0]
    base=time.monotonic()
    node.tick(base)
    for index in range(8):
        node._on_map(world)
        node.tick(base+2.0+index*2.0)
    assert node.exploration_state['state']=='waiting_for_map_clearance'
    assert node._start_clearance_attempts==5
    assert node._exploration_goal is None
    assert transport.last_command==(0.,0.)


def test_shared_frontier_goal_failure_event_carries_diagnosis(monkeypatch):
    """共享核心目标下发失败也留下事件，并携带只读目标诊断与配置快照。"""
    node,transport,world=make_shared()
    assert node.start_exploration()[0]
    now=time.monotonic()
    node.tick(now)
    node.nav.finish('cancelled','fixture')
    node._exploration_goal=None
    diagnosis={'role':'goal','status':'goal_blocked','inflation_radius_m':0.45,
               'inflation_sources':{'unknown':{'cell':[7,7]}},
               'map_data_sha256':'abc123'}
    node.nav.last_goal_diagnosis=dict(diagnosis)
    monkeypatch.setattr(node,'_submit_exploration_goal',
                        lambda *args,**kwargs:(False,'shared_core:goal_blocked'))
    node._shared_frontier_tick(now+1.0,node.map_pose())
    failures=[event for event in node.events.recent(30)
              if event['code']=='shared_frontier_goal_failed']
    assert failures
    detail=failures[-1]['detail']
    assert detail['goal_diagnosis']==diagnosis
    assert detail['inflate_m']==node.config.get('nav.inflate_m')==0.45
    assert detail['allow_unknown'] is False
    assert detail['map_revision']==node.map_revision
    assert node.exploration_state['state']=='active'


def test_shared_exploration_stops_on_localization_loss():
    node,transport,_=make_shared();assert node.start_exploration()[0];node.tick()
    base=time.monotonic()
    node.frame=None
    node.tick(base)
    # A single stale pose stops motion but holds the mission for the grace window.
    assert node.exploration_state['state']=='active'
    assert transport.last_command==(0.,0.)
    node.tick(base+1.1)
    assert node.exploration_state['state']=='cancelled'
    assert transport.last_command==(0.,0.)


def test_config_api_switches_both_explorer_and_astar_and_refuses_active_switch():
    from host_ui.app.server import create_app
    from host_ui.app.explore import ExplorationPlanner
    app=create_app(Config({'record':{'enabled':False}}),auto_connect=False)
    app.state.node=HostNode(Config({'record':{'enabled':False}}))
    endpoint=next(r.endpoint for r in app.routes if getattr(r,'path',None)=='/api/config'
                  and 'POST' in getattr(r,'methods',set()))
    node=app.state.node
    original_limits=dict(node.config.get('limits'));original_safety=dict(node.config.get('safety'))
    assert endpoint({'explore':{'shared_core_enabled':True}})['ok']
    assert isinstance(node.explorer,HostExplorationAdapter)
    assert node.nav.nav['shared_exploration_core_enabled'] is True
    assert node.config.get('limits')==original_limits and node.config.get('safety')==original_safety
    node.exploration_state['state']='active'
    assert not endpoint({'explore':{'shared_core_enabled':False}})['ok']
    assert isinstance(node.explorer,HostExplorationAdapter)
    node.exploration_state['state']='idle'
    assert endpoint({'explore':{'shared_core_enabled':False}})['ok']
    assert isinstance(node.explorer,ExplorationPlanner)
    assert node.nav.nav['shared_exploration_core_enabled'] is False
