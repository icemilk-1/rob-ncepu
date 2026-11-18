"""Analytic geometry checks for evaluation-only clearance reconstruction."""
import unittest

import mujoco

from mujoco_navigation import scene_clearance_audit


class SceneClearanceTests(unittest.TestCase):
    def setUp(self):
        self.model = mujoco.MjModel.from_xml_string('''
        <mujoco><worldbody>
          <body name="base_fixture" mocap="true"><geom size=".01" contype="0" conaffinity="0"/></body>
          <body pos="0 0 .33"><freejoint name="root"/>
            <geom name="navigation_envelope" type="box" size=".3 .22 .1"/>
          </body>
          <geom name="wall" type="box" pos="2 0 .33" size=".1 .1 .1" group="3"/>
        </worldbody></mujoco>''')
        self.config = {"robot_position_m": [0, 0, .33],
                       "navigation": {"random_seed": 42}}
        self.trace = [[.05, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]]
        self.inputs = [{"timestamp_s": 0, "dt_s": .05}]

    def test_box_distance_matches_analytic_surface_gap(self):
        result = scene_clearance_audit(self.model, self.config, self.trace, self.inputs)
        self.assertTrue(result["complete"])
        self.assertEqual(result["sample_count"], 1)
        self.assertAlmostEqual(result["minimum_clearance_m"], 1.6, places=8)

    def test_time_misalignment_cannot_produce_valid_clearance(self):
        self.inputs[0]["timestamp_s"] = .01
        result = scene_clearance_audit(self.model, self.config, self.trace, self.inputs)
        self.assertFalse(result["complete"])
        self.assertIsNone(result["minimum_clearance_m"])

    def test_missing_input_frames_cannot_produce_valid_clearance(self):
        result = scene_clearance_audit(self.model, self.config, self.trace, [])
        self.assertFalse(result["complete"])
        self.assertIsNone(result["minimum_clearance_m"])
