"""Curriculum randomization, promotion gates and reward-loophole checks."""

from pathlib import Path
import json
import sys
import unittest

import numpy as np

PROJECT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT))
sys.path.insert(0, str(PROJECT / "controllers/sensor_capture"))

from rl.curriculum import (STAGE_ORDER, STAGE_SPECS, curriculum_reward_terms,
                           passes_gate, sample_episode)
from rl.environment import LocalNavigationEnv


class CurriculumTests(unittest.TestCase):
    def test_all_stages_initialize_with_shared_guard_and_legacy_encoder(self):
        ruins = json.loads((PROJECT / "config/ruins_reference.json").read_text())
        for stage in STAGE_ORDER:
            env = LocalNavigationEnv(task="curriculum", curriculum_stage=stage)
            try:
                observation, _ = env.reset(seed=81200 + STAGE_ORDER.index(stage))
                self.assertEqual(observation.shape, (2997,))
                self.assertTrue(np.isfinite(observation).all())
                self.assertAlmostEqual(env.session.settings["robot_radius_m"],
                                       ruins["mujoco_navigation"]["robot_radius_m"])
                self.assertAlmostEqual(env.session.settings["planning_clearance_m"],
                                       ruins["mujoco_navigation"]["planning_clearance_m"])
                self.assertFalse(env.episode_config["navigation"]["policy_fallback"])
                self.assertEqual(len(env.episode_config["obstacles"]), 4)
                _, _, terminated, _, info = env.step(np.array([-1.0, 0.0], dtype=np.float32))
                self.assertFalse(info["collision"])
                self.assertFalse(terminated)
            finally:
                env.close()

    def test_curriculum_layouts_are_seeded_random_and_within_scene_bounds(self):
        for stage in STAGE_ORDER:
            first = sample_episode(stage, np.random.default_rng(100 + STAGE_ORDER.index(stage)))
            repeated = sample_episode(stage, np.random.default_rng(100 + STAGE_ORDER.index(stage)))
            other = sample_episode(stage, np.random.default_rng(300 + STAGE_ORDER.index(stage)))
            self.assertEqual(first, repeated)
            self.assertTrue(np.isclose(first["distance_m"], np.linalg.norm(
                np.asarray(first["goal_xy_m"]) - np.asarray(first["start_xy_m"]))))
            self.assertLessEqual(STAGE_SPECS[stage]["distance_m"][0], first["distance_m"])
            self.assertLessEqual(first["distance_m"], STAGE_SPECS[stage]["distance_m"][1])
            self.assertNotEqual(first["goal_xy_m"], other["goal_xy_m"])
            self.assertEqual(len(first["checkpoints_xy_m"]), 3 if stage == "S3" else 1)
            for point in [first["start_xy_m"], first["goal_xy_m"]] + first["checkpoints_xy_m"]:
                self.assertTrue(-5.8 < point[0] < 5.8 and -4.8 < point[1] < 4.8)

    def test_s4_u_layout_has_clear_opening_and_reorientation_target(self):
        episode = sample_episode("S4", np.random.default_rng(407))
        positions = episode["obstacles"]
        start = np.asarray(episode["start_xy_m"])
        goal = np.asarray(episode["goal_xy_m"])
        cap = np.asarray(positions["curriculum_obstacle_0"][:2])
        lower = np.asarray(positions["curriculum_obstacle_1"][:2])
        upper = np.asarray(positions["curriculum_obstacle_2"][:2])
        self.assertGreater(cap[0], start[0])
        self.assertLess(goal[0], start[0])
        self.assertLess(lower[1], start[1])
        self.assertGreater(upper[1], start[1])
        self.assertAlmostEqual(upper[1] - lower[1], 1.44)

    def test_curriculum_reward_discourages_idling_and_unsafe_requests(self):
        idle = curriculum_reward_terms(0, False, False, False, False, 1.0, 12.0, 0.0)
        moving = curriculum_reward_terms(0.01, False, False, False, False, 1.0, 0.0, 0.0)
        dangerous = curriculum_reward_terms(0, False, False, False, True, 1.0, 0.0, 0.0)
        self.assertLess(sum(idle.values()), 0)
        self.assertGreater(moving["progress"], sum(idle.values()))
        self.assertEqual(dangerous["unsafe"], -0.12)
        self.assertLess(dangerous["unsafe"], dangerous["time"])
        self.assertLess(curriculum_reward_terms(-0.01, False, False, False, False,
                                                1.0, 0.0, 0.0)["progress"], 0)
        self.assertEqual(curriculum_reward_terms(0, True, False, False, False,
                                                1.0, 0.0, 0.0)["local_goal"], 3.0)
        self.assertEqual(curriculum_reward_terms(0, False, False, True, False,
                                                1.0, 0.0, 0.0)["collision"], -20.0)

    def test_stage_promotion_requires_success_safety_and_no_collision(self):
        safe = {"episodes": 5, "success_rate": 0.8, "collision_rate": 0.0,
                "unsafe_proposal_rate": 0.2}
        self.assertEqual(passes_gate("S0", safe), (True, []))
        passed, reasons = passes_gate("S0", dict(safe, unsafe_proposal_rate=0.9))
        self.assertFalse(passed)
        self.assertIn("unsafe_proposal_rate_above_gate", reasons)
        passed, reasons = passes_gate("S0", dict(safe, collision_rate=0.2))
        self.assertFalse(passed)
        self.assertIn("collision_observed", reasons)
