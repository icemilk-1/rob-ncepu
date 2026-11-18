"""Directed checks added for P3.1 PPO guard reconstruction and edge cases."""
import json
from pathlib import Path
import sys
import unittest

import numpy as np

PROJECT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT / "controllers/sensor_capture"))
from navigation_core.contracts import VelocityCommand
from navigation_core.local_policy import guarded_policy_command
from navigation_core.session import NavigationSession


class FixedPolicy:
    def __init__(self, action):
        self.action = action

    def predict(self, session, now):
        return self.action


class P31GuardDiagnosticsTests(unittest.TestCase):
    def setUp(self):
        from mujoco_navigation import configure_navigation
        config = json.loads((PROJECT / "config/sensor_lab.json").read_text(encoding="utf-8"))
        configure_navigation(config, "sensor_lab")
        self.session = NavigationSession(config, [0, 0, 0])
        self.session.grid.log_odds[:] = -1.0
        self.session.motion = None
        self.preferred = VelocityCommand(0.03, 0.0, 1.0, 1.3)

    def test_tiny_positive_ppo_speed_still_passes_through_guard(self):
        command = guarded_policy_command(self.session, FixedPolicy([-0.98, 0.0]), self.preferred, 1.0)
        self.assertAlmostEqual(command.linear_x_m_s, 0.0015, places=10)
        self.assertFalse(self.session.local_policy_debug["intervened"])

    def test_repeated_dangerous_action_is_rejected_and_trace_is_observational(self):
        self.session.grid.log_odds[:] = 1.0
        without_trace = self.session.check_local_candidate(0.08, 0.0)
        trace = []
        with_trace = self.session.check_local_candidate(0.08, 0.0, trace=trace)
        self.assertEqual(without_trace, with_trace)
        self.assertEqual(with_trace[0:2], (False, 0.0))
        self.assertEqual(with_trace[2], "occupied")
        self.assertEqual(trace[0]["reason"], "occupied")
        self.assertTrue(trace[0]["cells"])
        first = guarded_policy_command(self.session, FixedPolicy([1.0, 0.0]), self.preferred, 1.0)
        first_reason = self.session.local_policy_debug["reason"]
        second = guarded_policy_command(self.session, FixedPolicy([1.0, 0.0]), self.preferred, 1.05)
        self.assertTrue(first.is_zero and second.is_zero)
        self.assertEqual(first_reason, "unsafe_occupied")
        self.assertEqual(self.session.local_policy_debug["reason"], first_reason)

    def test_invalid_observation_features_stop_before_policy_inference(self):
        class UnreachablePolicy:
            def predict(self, *_):
                raise AssertionError("policy inference must not run")
        self.session.local_policy_preparation_error = "invalid_grid"
        command = guarded_policy_command(self.session, UnreachablePolicy(), self.preferred, 1.0)
        self.assertTrue(command.is_zero)
        self.assertEqual(self.session.local_policy_debug["reason"], "observation_encoding_invalid_grid")


if __name__ == "__main__":
    unittest.main()
