import unittest
from pathlib import Path
import sys

from lite2_sim.hardware.dynamic_obstacle_layer import DynamicObstacleLayer
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'controllers' / 'sensor_capture'))
from navigation_core.exploration_grid import ExplorationGrid, start_diagnosis


class DynamicObstacleLayerTests(unittest.TestCase):
    def setUp(self):
        self.layer = DynamicObstacleLayer(
            free_evidence_threshold=3, observation_timeout=0.5,
            dynamic_obstacle_decay=8.0, local_map_window=4.0,
            sensor_stale_timeout=0.25)
        self.width = self.height = 20
        self.origin = (0.0, 0.0)
        self.sensor = (0.25, 0.25)
        self.person = (1.25, 0.25)
        self.base = [0] * (self.width * self.height)
        self.target = (12, 2)
        self.base[self.target[1] * self.width + self.target[0]] = 100

    def observe(self, stamp, received, endpoints):
        return self.layer.observe(
            stamp=stamp, received_at=received, sensor_xy=self.sensor,
            endpoints_xy=endpoints, width=self.width, height=self.height,
            resolution=0.1, origin_xy=self.origin, base_data=self.base)

    def test_person_disappears_only_after_consecutive_free_rays(self):
        occupied = self.observe(1.0, 1.0, [self.person])
        self.assertTrue(occupied["accepted"])
        cell = (12, 2)
        self.assertEqual(self.layer.merge(self.base, now=1.0)[52], 100)
        for index in range(2):
            self.observe(1.1 + index * 0.1, 1.1 + index * 0.1, [(1.8, 0.25)])
        self.assertEqual(self.layer.merge(self.base, now=1.3)[cell[1] * 20 + cell[0]], 100)
        self.observe(1.3, 1.3, [(1.8, 0.25)])
        self.assertEqual(self.layer.merge(self.base, now=1.3)[cell[1] * 20 + cell[0]], 0)

    def test_return_endpoint_stops_ray_and_preserves_wall_behind(self):
        wall_cell = (8, 2)
        wall_data = [0] * (20 * 20)
        wall_data[wall_cell[1] * 20 + wall_cell[0]] = 100
        self.observe(2.0, 2.0, [(0.85, 0.25)])
        self.observe(2.1, 2.1, [(0.85, 0.25)])
        merged = self.layer.merge(wall_data, now=2.1)
        self.assertEqual(merged[wall_cell[1] * 20 + wall_cell[0]], 100)
        self.assertEqual(merged[12 * 20 + 2], 0)

    def test_occluded_cells_are_not_cleared(self):
        self.observe(3.0, 3.0, [self.person])
        self.observe(3.1, 3.1, [(0.85, 0.25)])
        self.observe(3.2, 3.2, [(0.85, 0.25)])
        merged = self.layer.merge(self.base, now=3.2)
        self.assertEqual(merged[52], 100)

    def test_stale_scan_has_no_side_effect_and_decay_does_not_free_base(self):
        self.observe(4.0, 4.0, [self.person])
        revision = self.layer.revision
        result = self.layer.observe(
            stamp=4.0, received_at=5.0, sensor_xy=self.sensor,
            endpoints_xy=[(1.8, 0.25)], width=20, height=20,
            resolution=0.1, origin_xy=self.origin, base_data=self.base)
        self.assertFalse(result["accepted"])
        self.assertEqual(self.layer.revision, revision)
        merged = self.layer.merge(self.base, now=13.0)
        self.assertEqual(merged[52], 100)

    def test_unobserved_dynamic_hit_decays_to_unknown_not_free(self):
        free_base = [0] * (20 * 20)
        self.observe(5.0, 5.0, [self.person])
        merged = self.layer.merge(free_base, now=14.0)
        self.assertEqual(merged[52], -1)
        self.observe(14.1, 14.1, [(1.8, 0.25)])
        self.observe(14.2, 14.2, [(1.8, 0.25)])
        self.assertEqual(self.layer.merge(free_base, now=14.2)[52], -1)
        self.observe(14.3, 14.3, [(1.8, 0.25)])
        self.assertEqual(self.layer.merge(free_base, now=14.3)[52], 0)

    def test_no_hit_behind_endpoint_and_no_unknown_promotion(self):
        self.observe(6.0, 6.0, [(0.85, 0.25)])
        unknown_data = [0] * (20 * 20)
        unknown_data[52] = -1
        self.observe(6.1, 6.1, [(0.85, 0.25)])
        self.observe(6.2, 6.2, [(0.85, 0.25)])
        self.assertEqual(self.layer.merge(unknown_data, now=6.2)[52], -1)

    def test_start_diagnosis_requires_provenance_for_static_dynamic_or_self(self):
        values = [0] * (40 * 40)
        blocker = (22, 20)
        values[blocker[1] * 40 + blocker[0]] = 100
        grid = ExplorationGrid(40, 40, 0.1, (-2.0, -2.0, 0.0), values)
        pose = (0.05, 0.05, 0.0)
        self.assertEqual(start_diagnosis(grid, pose, radii=(0.45,))['diagnosis_code'],
                         'START_BLOCKED_UNKNOWN_SOURCE')
        self.assertEqual(start_diagnosis(grid, pose, radii=(0.45,),
                         dynamic_cells=(blocker,))['diagnosis_code'],
                         'START_BLOCKED_DYNAMIC')
        self.assertEqual(start_diagnosis(grid, pose, radii=(0.45,),
                         self_cells=(blocker,))['diagnosis_code'],
                         'START_BLOCKED_SELF_OBSERVATION')
        self.assertEqual(start_diagnosis(grid, pose, radii=(0.45,),
                         tf_valid=False)['diagnosis_code'], 'START_INVALID_TF')
        self.assertEqual(start_diagnosis(grid, pose, radii=(0.45,),
                         sensor_fresh=False)['diagnosis_code'], 'START_SENSOR_STALE')


if __name__ == "__main__":
    unittest.main()
