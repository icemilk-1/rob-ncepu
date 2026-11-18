"""MuJoCo-session shared exploration regressions (no robot connection)."""
import json
import sys
import unittest
from pathlib import Path
from unittest.mock import patch
import numpy as np

PROJECT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(PROJECT));sys.path.insert(0,str(PROJECT/'controllers/sensor_capture'))
from mujoco_navigation import configure_navigation
from navigation_core.session import NavigationSession
from navigation_core.grid import OccupancyGrid
from navigation_core.contracts import NavigationObservation,MotionObservation


def setup(shared=True):
    cfg=configure_navigation(json.loads((PROJECT/'config/sensor_lab.json').read_text(encoding='utf-8')),'sensor_lab')
    cfg['navigation'].update(exploration_mode=True,shared_exploration_core_enabled=shared,
        initial_mapping_duration_s=0.,local_controller='pure_pursuit')
    cfg['exploration']={'inflate_m':.45,'max_backoff_m':.6,'min_frontier_cells':3,'min_goal_distance_m':.5}
    grid=OccupancyGrid((8,8),.1);grid.log_odds.fill(0.);grid.log_odds[15:65,15:65]=-1.;grid.scan_count=6
    session=NavigationSession(cfg,(.05,.05,0.),grid)
    return session


class SharedSessionTests(unittest.TestCase):
    def test_disabled_uses_original_planner(self):
        session=setup(False)
        self.assertIsNone(session.shared_explorer)
        session._replan(0.)
        self.assertNotIn('shared_core',session.history[-1])

    def test_enabled_uses_shared_target_and_path(self):
        session=setup()
        session._replan(0.)
        self.assertEqual(session.plan.status,'exploring')
        self.assertEqual(session.plan.target_xy,tuple(session.shared_frontier_decision['goal']))
        self.assertEqual(session.plan.path,session.shared_frontier_decision['path'])

    def test_blocked_start_never_enters_native_radius_reduction_or_recovery(self):
        session=setup();session.grid.log_odds[40,40]=2.
        session.last_observation=NavigationObservation(0.,'base_link',[],True,'fixture')
        with patch.object(session,'_recover',side_effect=AssertionError('physical recovery must not run')):
            command=session.tick(0.,MotionObservation(0.,0.,0.))
        self.assertTrue(command.is_zero)
        self.assertEqual(session.status,'start_blocked')
        self.assertEqual(session.shared_explorer.core.cfg['inflate_m'],.45)
        self.assertIsNone(session.recovery)

    def test_invalid_localization_stops_before_shared_planning(self):
        session=setup();session.pose[0]=float('nan')
        command=session.tick(0.,MotionObservation(0.,0.,0.))
        self.assertTrue(command.is_zero);self.assertEqual(session.status,'localization_lost')


if __name__=='__main__':unittest.main()
