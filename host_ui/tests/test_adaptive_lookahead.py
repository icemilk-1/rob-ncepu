"""One-factor candidate: target selection changes, safety/arrival do not."""
import math
import pytest
from host_ui.app.config import Config
from host_ui.app.nav import PointNavigator
from host_ui.app.types import GridMap
from navigation_core.pure_pursuit import adaptive_lookahead_distance


def settings(enabled=True):
    return dict(adaptive_lookahead_enabled=enabled,lookahead_m=.45,
                adaptive_lookahead_min_m=.20,adaptive_lookahead_time_s=.8,
                inflate_m=.45,max_speed_m_s=.15,max_yaw_rad_s=.4,
                tolerance_m=.30,yaw_tolerance_deg=15.)


def grid():
    return GridMap(120,120,.05,(-3,-3,0),bytes(120*120))


@pytest.mark.parametrize('velocity',[None,0.,.05,-.05,.15,1.,float('nan'),float('inf')])
def test_disabled_candidate_preserves_baseline_preview(velocity):
    assert adaptive_lookahead_distance(settings(False),velocity)==.45


def test_preview_monotonic_and_bounded_for_both_travel_directions():
    positive=[adaptive_lookahead_distance(settings(),v/100) for v in range(201)]
    negative=[adaptive_lookahead_distance(settings(),-v/100) for v in range(201)]
    assert positive==sorted(positive)==negative
    assert positive[0]==.20 and positive[-1]==.45
    assert all(.20<=v<=.45 for v in positive)
    assert adaptive_lookahead_distance(settings(),.1)==pytest.approx(.28)


@pytest.mark.parametrize('velocity',[None,float('nan'),float('inf'),'invalid'])
def test_missing_or_bad_feedback_falls_back_to_frozen_preview(velocity):
    assert adaptive_lookahead_distance(settings(),velocity)==.45


def test_parameter_normalization_does_not_alter_safety_or_limits():
    baseline=Config()
    candidate=Config({'nav':dict(settings(),adaptive_lookahead_min_m=9.,adaptive_lookahead_time_s=float('nan'))})
    assert candidate.get('limits')==baseline.get('limits')
    assert candidate.get('safety')==baseline.get('safety')
    assert candidate.get('nav.inflate_m')==.45
    assert candidate.get('nav.adaptive_lookahead_min_m')==.45
    assert candidate.get('nav.adaptive_lookahead_time_s')==.8
    assert Config({'nav':{'adaptive_lookahead_enabled':'false'}}).get('nav.adaptive_lookahead_enabled') is False


def test_host_turn_target_changes_without_replanning_or_limit_changes():
    world=grid();pose=(0.,0.,0.)
    result=[]
    for enabled in (False,True):
        nav=PointNavigator(settings(enabled),{'max_forward_m_s':.15,'max_yaw_rad_s':.4})
        assert nav.set_goal(1.,1.,None,world,pose,0.)[0]
        # Same explicit, obstacle-free bend; A* itself is not changed.
        nav._path=[(0.,0.),(.25,0.),(1.,1.)]
        command=nav.update(.04,pose,world,linear_speed_m_s=.1)
        snapshot=nav.snapshot()
        assert abs(command[0])<=.15 and abs(command[1])<=.4
        assert nav.nav['inflate_m']==.45 and nav.nav['tolerance_m']==.30
        result.append(snapshot)
    assert result[0].path==result[1].path
    assert result[1].tracking['lookahead_distance_m']<result[0].tracking['lookahead_distance_m']
    assert result[1].tracking['lookahead_target_map_m'][1]<result[0].tracking['lookahead_target_map_m'][1]


def test_arrival_and_heading_alignment_remain_separate_and_identical():
    world=grid()
    for pose,expected in [((0.,0.,0.),'aligning'),((0.,0.,90.),'arrived')]:
        commands=[]
        for enabled in (False,True):
            nav=PointNavigator(settings(enabled),{'max_forward_m_s':.15,'max_yaw_rad_s':.4})
            assert nav.set_goal(.1,.1,90.,world,pose,0.)[0]
            commands.append(nav.update(.04,pose,world,linear_speed_m_s=.1))
            assert nav.snapshot().state==expected
            assert commands[-1][0]==0.
        assert commands[0]==commands[1]


def test_blocked_start_is_still_rejected_by_same_inflation():
    world=grid();cx,cy=world.world_to_index(0,0);world.set(cx+2,cy,100)
    for enabled in (False,True):
        nav=PointNavigator(settings(enabled),{})
        assert not nav.set_goal(1.,0.,None,world,(0.,0.,0.),0.)[0]


def test_no_feedback_candidate_matches_baseline_host_command():
    world=grid();results=[]
    for enabled in (False,True):
        nav=PointNavigator(settings(enabled),{})
        assert nav.set_goal(1.,1.,None,world,(0.,0.,0.),0.)[0]
        results.append(nav.update(.04,(0.,0.,0.),world))
    assert results[0]==results[1]


@pytest.mark.parametrize('age,expected',[(.1,.28),(2.,.45)])
def test_host_node_uses_only_fresh_velocity_feedback(monkeypatch,age,expected):
    import time
    from dataclasses import replace
    from host_ui.tests.test_node import make_node
    node,transport=make_node()
    node.load_map(grid())
    node.config.update({'nav':settings(),'safety':{'require_operator':False}})
    node.nav.update_config(node.config.get('nav'),node.config.get('limits'))
    node.frame=replace(node.frame,velocity_body=(.1,0.,0.))
    current_status=transport.status()
    monkeypatch.setattr(transport,'status',lambda:dict(current_status,last_frame_age_s=age))
    now=time.monotonic()
    assert node.nav.set_goal(1.,0.,None,node.map,(0.,0.,0.),now)[0]
    node.tick(now+.04)
    assert node.nav.snapshot().tracking['lookahead_distance_m']==pytest.approx(expected)


def test_recording_keeps_tracking_feedback_and_timing_semantics(tmp_path):
    import json
    from host_ui.tests.test_node import make_node
    node,_=make_node();node.recorder.root=tmp_path
    assert node.start_recording()[0]
    node._last_row_time=0.
    node.tick()
    directory=node.recorder.directory;node.stop_recording()
    row=json.loads((directory/'telemetry.jsonl').read_text(encoding='utf-8').splitlines()[0])
    assert 'nav_tracking' in row and 'robot_localization' in row and 'onboard_execution' in row
    timing=row['control_timing']
    assert timing['control_cycle_interval_s'] is not None
    assert timing['send_enqueue_s']>=0
    assert 'not onboard receive' in timing['send_time_semantics']
