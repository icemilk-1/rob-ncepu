"""Same-input decisions, conservative rejection and adapter regressions."""
import json
import math
import sys
import threading
from pathlib import Path
import numpy as np
import pytest

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT));sys.path.insert(0,str(ROOT/'lite2_sim/controllers/sensor_capture'))
from host_ui.app.types import GridMap
from host_ui.app.explore import find_frontiers as baseline_clusters
from host_ui.app.nav import _build_blocked,_line_of_sight,PointNavigator
from navigation_core.grid import OccupancyGrid
from navigation_core.exploration_grid import (ExplorationGrid,blocked_mask,line_clear,
    obstacle_bits,plan_path,shared_inflation,start_diagnosis)
from navigation_core.frontier_clusters import find_frontiers
from navigation_core.unified_frontier import UnifiedFrontier
from navigation_core.exploration_adapters import (from_host_grid,from_mujoco_grid,HostExplorationAdapter,MujocoExplorationAdapter)


CFG=dict(inflate_m=.45,max_backoff_m=.6,min_frontier_cells=3,
         min_goal_distance_m=.5,blacklist_ttl_s=3.,goal_hold_s=2.,switch_improvement=.25)


def maps():
    a=np.full((80,80),-1,np.int8);a[15:65,15:65]=0
    host=GridMap(80,80,.1,(-4.,-4.,0.),(a.astype(np.int16)&255).astype(np.uint8).tobytes())
    sim=OccupancyGrid((8,8),.1);sim.log_odds[:]=np.where(a==0,-1.,np.where(a==100,2.,0.))
    sim.session_id=host.session_id
    return host,sim


def test_same_map_two_adapters_identical_decision_sequence():
    host,sim=maps();a=HostExplorationAdapter(CFG);b=MujocoExplorationAdapter(CFG)
    for now,event in [(0.,None),(.5,None),(1.,'failed'),(1.5,None),(4.5,None)]:
        one=a.step(host,(.05,.05,0.),now,event=event)
        two=b.step(sim,(.05,.05,0.),now,event=event)
        assert json.dumps(one,sort_keys=True)==json.dumps(two,sort_keys=True)
    assert one['goal'] is not None


@pytest.mark.parametrize('inflate_m', [.45, 0.])
def test_frontier_heading_faces_anchor_or_uses_final_path_leg(inflate_m):
    data = np.zeros((40, 50), np.int8)
    data[:, 35:] = -1
    grid = ExplorationGrid(50, 40, .1, (0., 0., 0.), data)
    core = UnifiedFrontier(dict(CFG, inflate_m=inflate_m))
    pose = (1.05, 1.05, math.pi)
    decision = core.step(grid, pose, 0.)
    assert decision['status'] == 'goal_selected'
    goal_x, goal_y = decision['goal']
    anchor_x, anchor_y = find_frontiers(grid)[0].centroid
    if inflate_m:
        assert goal_x < anchor_x
        assert decision['goal_yaw_rad'] == pytest.approx(0.)
    else:
        assert decision['goal'] == pytest.approx((anchor_x, anchor_y))
        prev_x, prev_y = decision['path'][-2]
        expected = math.atan2(goal_y - prev_y, goal_x - prev_x)
        assert decision['goal_yaw_rad'] == pytest.approx(expected)
    held = core.step(grid, pose, .5)
    assert held['status'] == 'holding'
    assert held['goal_yaw_rad'] == decision['goal_yaw_rad']


def test_clusters_are_exact_extraction_of_host_baseline():
    host,_=maps();canonical=from_host_grid(host)
    assert [(f.cells,f.gain,f.centroid,f.anchor_cell) for f in find_frontiers(canonical)]==[
        (f.cells,f.gain,f.centroid,f.anchor_cell) for f in baseline_clusters(host)]


def test_host_inflation_is_bit_exact_for_both_current_and_historical_radius():
    host,_=maps();host.set(44,40,100);canonical=from_host_grid(host)
    for radius in (.30,.45):assert blocked_mask(canonical,radius)==_build_blocked(host,radius,False)[0]
    diag=start_diagnosis(canonical,(.05,.05,0.))
    assert diag['inflation']=={'0.3':False,'0.45':True}


@pytest.mark.parametrize('raw',[100,-1])
def test_start_rejection_never_clears_map_or_reduces_radius(raw):
    host,_=maps();host.set(40,40,raw);data=bytes(host.data)
    core=UnifiedFrontier(CFG);decision=core.step(from_host_grid(host),(.05,.05,0.),0.)
    assert decision['status']=='start_blocked' and decision['path']==[] and decision['goal'] is None
    assert bytes(host.data)==data and core.cfg['inflate_m']==.45


def test_host_grid_adapter_and_inflation_are_shared_until_content_changes():
    host,_=maps()
    first=from_host_grid(host)
    assert from_host_grid(host) is first
    assert blocked_mask(first,.45) is blocked_mask(first,.45)
    host.set(40,40,100)
    assert from_host_grid(host) is not first


def test_blocked_start_reports_operator_guidance_without_moving():
    """A blocked start still stops; the decision only names the nearest clear cell."""
    host,_=maps()
    # Field case: the start cell itself is free, but occupied cells ~0.4 m away
    # put it inside the 0.45 m inflation (the dog's own returns / nearby clutter).
    for dx,dy in ((4,0),(-4,0),(0,4),(0,-4)):
        host.set(40+dx,40+dy,100)
    canonical=from_host_grid(host)
    decision=UnifiedFrontier(CFG).step(canonical,(.05,.05,0.),0.)
    assert decision['status']=='start_blocked'
    assert decision['goal'] is None and decision['path']==[]
    escape=decision['start_escape']
    assert escape is not None
    assert escape['distance_m'] >= .45
    assert math.isfinite(escape['relative_deg']) and abs(escape['relative_deg']) <= 180.
    blocked=blocked_mask(canonical,CFG['inflate_m'])
    x,y=escape['cell']
    assert not blocked[y*canonical.width+x]


def test_no_corner_cut_and_unreachable_target():
    data=np.zeros((30,30),np.int8);data[:,15]=100
    grid=ExplorationGrid(30,30,.1,(0.,0.,0.),data)
    assert plan_path(grid,(.5,.5),(2.5,.5),0.)['status']=='unreachable'
    data=np.zeros((3,3),np.int8);data[0,1]=100;data[1,0]=100
    grid=ExplorationGrid(3,3,1.,(0.,0.,0.),data)
    assert not line_clear(grid,blocked_mask(grid,0.),(.5,.5),(1.5,1.5))
    assert plan_path(grid,(.5,.5),(1.5,1.5),0.)['status']=='unreachable'


def test_empty_map_endpoint_rounding_defect_fixed_without_corner_bypass():
    host=GridMap(140,140,.05,(-3.5,-3.5,0.),bytes(140*140))
    blocked=_build_blocked(host,.45,False)[0];a=(.35,0.);b=(1.,.3)
    assert not _line_of_sight(host,blocked,a,b)  # frozen deterministic defect
    canonical=from_host_grid(host)
    assert line_clear(canonical,blocked,a,b)
    assert line_clear(canonical,blocked,b,a)
    host.set(82,72,100)
    blocked=_build_blocked(host,.45,False)[0]
    assert not line_clear(from_host_grid(host),blocked,a,b)


def test_map_update_revalidates_retained_goal_before_hysteresis():
    host,_=maps();adapter=HostExplorationAdapter(CFG)
    first=adapter.step(host,(.05,.05,0.),0.)
    assert first['goal'] is not None
    cell=host.world_to_index(*first['goal']);host.set(*cell,100)
    second=adapter.step(host,(.05,.05,0.),.1)
    assert second['goal']!=first['goal']
    assert second['status']!='holding'


def test_ttl_suppression_and_failure_cooldown_recover_without_motion():
    host,_=maps();grid=from_host_grid(host);core=UnifiedFrontier(CFG)
    first=core.step(grid,(.05,.05,0.),0.)
    core.suppress(first['goal'],'unreachable',.1)
    assert core.step(grid,(.05,.05,0.),1.)['goal'] is None
    assert core.step(grid,(.05,.05,0.),3.2)['goal'] is not None
    for i in range(3):core.suppress(None,'failed',4.+i)
    assert core.step(grid,(.05,.05,0.),6.1)['status']=='cooldown'
    assert core.step(grid,(.05,.05,0.),12.)['goal'] is not None
    assert all(key not in core.last_decision for key in ('linear','angular','cmd_vel'))


@pytest.mark.parametrize('kwargs,status',[({'pose_valid':False},'localization_lost'),
                                        ({'map_valid':False},'map_invalid')])
def test_invalid_observation_yields_no_goal(kwargs,status):
    host,_=maps();result=UnifiedFrontier(CFG).step(from_host_grid(host),(.05,.05,0.),0.,**kwargs)
    assert result['status']==status and result['goal'] is None and not result['path']


def test_rotated_host_map_round_trip_uses_radians_in_core():
    host,_=maps();host.origin=(2.,-1.,37.)
    canonical=from_host_grid(host)
    for cell in [(0,0),(33,27),(79,79)]:
        world=host.cell_center(*cell)
        assert canonical.world_to_index(*world)==cell
        assert canonical.cell_center(*cell)==pytest.approx(world)


def test_native_sim_hard_constraints_remain_a_subset_of_shared_blocked():
    _,sim=maps();sim.log_odds[30,30]=2.
    canonical=from_mujoco_grid(sim,.7,.45)
    native=sim.inflated(.45,.7).ravel()
    shared=np.frombuffer(blocked_mask(canonical,.45),dtype=np.uint8)
    assert not np.any(native&~shared.astype(bool))


def test_host_shared_path_backend_and_baseline_switch_are_separate():
    host,_=maps();pose=(.05,.05,0.)
    for enabled in (False,True):
        nav=PointNavigator({'inflate_m':.45,'shared_exploration_core_enabled':enabled},{})
        assert nav.set_goal(1.,.05,None,host,pose,0.)[0]
        command=nav.update(.04,pose,host)
        assert command is not None and command[0]>=0


def test_cancellation_is_sticky_until_explicit_reset():
    host,_=maps();core=UnifiedFrontier(CFG);g=from_host_grid(host)
    assert core.step(g,(.05,.05,0.),0.)['goal'] is not None
    assert core.step(g,(.05,.05,0.),1.,event='cancelled')['status']=='cancelled'
    assert core.step(g,(.05,.05,0.),2.)['status']=='cancelled'
    core.reset();assert core.step(g,(.05,.05,0.),3.)['goal'] is not None


def test_completion_needs_closed_boundary_new_revisions_and_settle_time():
    a=np.zeros((30,30),np.int8);a[0,:]=100;a[-1,:]=100;a[:,0]=100;a[:,-1]=100
    core=UnifiedFrontier(CFG)
    for now,revision in [(0.,1),(4.,1),(4.5,2)]:
        g=ExplorationGrid(30,30,.1,(-1.5,-1.5,0.),a,revision=revision)
        assert core.step(g,(.05,.05,0.),now)['status']=='waiting_for_map'
    g=ExplorationGrid(30,30,.1,(-1.5,-1.5,0.),a,revision=3)
    assert core.step(g,(.05,.05,0.),5.)['status']=='map_complete'

def _clear_inflation_cache():
    from navigation_core import exploration_grid
    with exploration_grid._INFLATION_LOCK:
        exploration_grid._INFLATION_CACHE.clear()
        exploration_grid._INFLATION_INFLIGHT.clear()


def _bruteforce_mask(values,resolution,radius_m,unknown_blocks=True):
    height,width=values.shape
    obstacles=[(x,y) for y in range(height) for x in range(width)
               if values[y,x]>=50 or (values[y,x]<0 and unknown_blocks)]
    limit=(float(radius_m)/float(resolution))**2+1e-9
    out=bytearray(width*height)
    for y in range(height):
        for x in range(width):
            out[y*width+x]=1 if any((x-ox)**2+(y-oy)**2<=limit for ox,oy in obstacles) else 0
    return bytes(out)


def test_shared_inflation_matches_bruteforce_for_unknown_and_radius_cases():
    values=np.array([[0,0,-1,-1,0],[0,100,0,-1,0],[0,0,0,0,0],[0,0,0,50,0]],dtype=np.int8)
    grid=ExplorationGrid(5,4,.1,(0.,0.,0.),values)
    _clear_inflation_cache()
    for radius in (0.,.1,.15,.25):
        assert blocked_mask(grid,radius)==_bruteforce_mask(values,.1,radius,True),radius
    raw=(values.astype(np.int16)&255).astype(np.uint8).tobytes()
    known=shared_inflation(5,4,.1,.2,obstacle_bits(raw,unknown_blocks=False),unknown_blocks=False)
    assert known==_bruteforce_mask(values,.1,.2,False)


def test_shared_inflation_reacts_to_radius_policy_and_content_changes():
    _clear_inflation_cache()
    values=np.zeros((10,12),dtype=np.int8);values[0,0]=100;values[9,11]=-1
    grid=ExplorationGrid(12,10,.1,(0.,0.,0.),values)
    small=blocked_mask(grid,.1);large=blocked_mask(grid,.3)
    assert small!=large
    known=shared_inflation(12,10,.1,.1,obstacle_bits(grid.data,unknown_blocks=False),False)
    unknown=shared_inflation(12,10,.1,.1,obstacle_bits(grid.data,unknown_blocks=True),True)
    assert known!=unknown
    changed=values.copy();changed[5,6]=100
    assert blocked_mask(ExplorationGrid(12,10,.1,(0.,0.,0.),changed),.1)!=small


def test_exploration_planning_and_tracking_share_one_inflation(monkeypatch):
    from navigation_core import exploration_grid as eg
    _clear_inflation_cache()
    calls=[]
    original=eg._inflate_bits
    monkeypatch.setattr(eg,'_inflate_bits',
                        lambda *args,**kwargs: calls.append(1) or original(*args,**kwargs))
    host,_=maps();canonical=from_host_grid(host)
    core=UnifiedFrontier(CFG)
    core.step(canonical,(.05,.05,0.),0.)
    plan_path(canonical,(.05,.05),(2.,2.),CFG['inflate_m'])
    nav=PointNavigator({'shared_exploration_core_enabled':False,'inflate_m':CFG['inflate_m']},{})
    nav._blocked_for(host)
    assert len(calls)==1
    core.step(canonical,(.05,.05,0.),1.)
    plan_path(canonical,(.05,.05),(2.,2.),CFG['inflate_m'])
    nav._grid_signature=None
    nav._blocked_for(host)
    assert len(calls)==1


def test_shared_inflation_single_flight_for_concurrent_cold_requests(monkeypatch):
    from navigation_core import exploration_grid as eg
    _clear_inflation_cache()
    values=np.zeros((40,48),dtype=np.int8);values[20,24]=100
    grids=[ExplorationGrid(48,40,.1,(0.,0.,0.),values) for _ in range(4)]
    calls=[]
    original=eg._inflate_bits
    monkeypatch.setattr(eg,'_inflate_bits',
                        lambda *args,**kwargs: calls.append(1) or original(*args,**kwargs))
    barrier=threading.Barrier(len(grids));results=[]
    def worker(grid):
        barrier.wait();results.append(blocked_mask(grid,.3))
    threads=[threading.Thread(target=worker,args=(grid,)) for grid in grids]
    for thread in threads:thread.start()
    for thread in threads:thread.join(20)
    assert len(calls)==1
    assert len(results)==len(grids)
    assert all(result is results[0] for result in results)


@pytest.mark.parametrize('shared', [False, True])
def test_republished_map_reuses_mask_until_obstacle_changes(monkeypatch, shared):
    from host_ui.app.explore import create_exploration_planner
    from navigation_core import exploration_grid as eg

    _clear_inflation_cache()
    transforms = []
    inflate = eg._inflate_bits

    def counted(width, height, radius_cells, bits):
        if radius_cells:
            transforms.append(radius_cells)
        return inflate(width, height, radius_cells, bits)

    monkeypatch.setattr(eg, '_inflate_bits', counted)
    host, _ = maps()
    pose = (.05, .05, 0.)
    explorer = create_exploration_planner(dict(CFG, shared_core_enabled=shared))
    goal = explorer.next_goal(host, pose, 0.)
    assert goal is not None
    nav = PointNavigator(dict(CFG, shared_exploration_core_enabled=shared), {})
    assert nav.set_goal(*goal, None, host, pose, 0.)[0]
    nav.update(.04, pose, host)
    mask = nav._blocked_for(host)
    assert isinstance(mask, bytes)
    assert mask is blocked_mask(from_host_grid(host), CFG['inflate_m'])
    assert len(transforms) == 1

    duplicate = GridMap(host.width, host.height, host.resolution, host.origin, host.data)
    duplicate.source_stamp = 42.
    nav._replan(.08, pose, duplicate)
    assert nav.state == 'following'
    assert nav._blocked_for(duplicate) is mask
    assert len(transforms) == 1

    duplicate.set(*duplicate.world_to_index(*pose[:2]), 100)
    assert nav.update(.12, pose, duplicate) == (0., 0.)
    assert nav.state == 'blocked'
    assert len(transforms) == 2

def test_start_bubble_uses_smaller_self_inflation_only_near_the_robot():
    values=np.zeros((21,21),dtype=np.int8)
    values[10,14]=100          # 0.4 m to +x of the start cell (0.1 m cells)
    grid=ExplorationGrid(21,21,.1,(0.,0.,0.),values)
    assert blocked_mask(grid,.45)[10*21+10]
    assert not blocked_mask(grid,.30)[10*21+10]
    plain=UnifiedFrontier(dict(CFG))
    assert plain.step(grid,(1.05,1.05,0.),0.)['status']=='start_blocked'
    cfg=dict(CFG);cfg['start_inflate_m']=.30
    bubbled=UnifiedFrontier(cfg).step(grid,(1.05,1.05,0.),0.)
    assert bubbled['status']!='start_blocked'
    # The bubble never mutates the shared strict mask or clears the obstacle.
    assert blocked_mask(grid,.45)[10*21+10]
    assert blocked_mask(grid,.45)[10*21+14]

def test_shared_plan_path_uses_the_start_exit_zone():
    values=np.zeros((21,21),dtype=np.int8);values[10,14]=100
    grid=ExplorationGrid(21,21,.1,(0.,0.,0.),values)
    assert plan_path(grid,(1.05,1.05),(1.05,1.85),.45)['status']=='start_blocked'
    result=plan_path(grid,(1.05,1.05),(1.05,1.85),.45,start_inflate_m=.10)
    assert result['status']=='path_found',result


def test_unreachable_frontier_uses_safe_adjacent_alternating_sweeps():
    cells = np.full((80, 80), 100, np.int8)
    cells[8:72, 8:46] = 0
    cells[25:55, 55:64] = 0
    cells[25:55, 64:72] = -1
    grid = ExplorationGrid(80, 80, .1, (-4., -4., 0.), cells)
    core = UnifiedFrontier(dict(CFG, coverage_sweeps=True))
    pose = (-1.5, -.05, math.pi / 2)
    first = core.step(grid, pose, 0.)
    assert first['reason'] == 'coverage_sweep'
    assert first['raw_frontiers'] > 0
    assert all(line_clear(grid, blocked_mask(grid, CFG['inflate_m']), a, b)
               for a, b in zip(first['path'], first['path'][1:]))
    first_pending = core.coverage.pending
    second = core.step(grid, (*first['goal'], math.pi / 2), 1., event='arrived')
    assert second['reason'] == 'coverage_sweep'
    assert second['covered_sweeps'] == 1
    assert first_pending[0] in core.coverage.completed
    assert core.coverage.pending[0][0] != first_pending[0][0]
    assert core.coverage.pending[1] == -first_pending[1]


def test_blocked_goal_records_read_only_diagnosis():
    values=np.zeros((21,21),dtype=np.int8);values[10,16]=100
    grid=ExplorationGrid(21,21,.1,(0.,0.,0.),values)
    data=bytes(grid.data)
    result=plan_path(grid,(1.05,1.05),(1.65,1.05),.45)   # goal cell (16,10) occupied
    assert result['status']=='goal_blocked' and result['path']==[]
    diagnosis=result['goal_diagnosis']
    assert diagnosis['role']=='goal'
    assert diagnosis['status']=='goal_blocked'
    assert diagnosis['cell']==[16,10]
    assert diagnosis['raw_value']==100
    assert 'occupied' in diagnosis['inflation_sources']
    assert diagnosis['diagnosis_code'].startswith('GOAL_')
    # Evidence only: the map and the strict mask are not touched.
    assert bytes(grid.data)==data
    assert blocked_mask(grid,.45)[10*21+16]


def test_open_frontier_keeps_priority_over_coverage():
    host, _ = maps()
    core = UnifiedFrontier(dict(CFG, coverage_sweeps=True))
    result = core.step(from_host_grid(host), (.05, .05, 0.), 0.)
    assert result['reason'] == 'ranked_reachable_frontier'
    assert core.coverage.pending is None
