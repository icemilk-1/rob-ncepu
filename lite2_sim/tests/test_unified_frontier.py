"""Same-input decisions, conservative rejection and adapter regressions."""
import json
import math
import sys
from pathlib import Path
import numpy as np
import pytest

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT));sys.path.insert(0,str(ROOT/'lite2_sim/controllers/sensor_capture'))
from host_ui.app.types import GridMap
from host_ui.app.explore import find_frontiers as baseline_clusters
from host_ui.app.nav import _build_blocked,_line_of_sight,PointNavigator
from navigation_core.grid import OccupancyGrid
from navigation_core.exploration_grid import ExplorationGrid,blocked_mask,line_clear,plan_path,start_diagnosis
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
