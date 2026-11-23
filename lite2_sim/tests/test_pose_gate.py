"""有界位姿校正门禁的回归测试（纯函数，不需要 ROS 或机器人）。"""
import ast
import math
from pathlib import Path
import unittest

from lite2_sim.hardware import pose_gate
from lite2_sim.hardware.pose_gate import (CorrectionGate,
                                          MapOdomConsistencyGate,
                                          PoseStepGate)

SOURCE = Path(__file__).resolve().parents[1] / "hardware" / "pose_gate.py"


def yaw_quat(yaw_deg):
    half = math.radians(float(yaw_deg)) / 2.0
    return (0.0, 0.0, math.sin(half), math.cos(half))


def sample(stamp, x, y, z=0.0, yaw=0.0, **extra):
    data = dict(source_stamp_s=stamp, xyz=(x, y, z), quat=yaw_quat(yaw),
                parent="map", child="odom")
    data.update(extra)
    return data


class BaselineAndGrowthTests(unittest.TestCase):
    def test_first_sample_establishes_baseline(self):
        verdict = CorrectionGate().observe(sample(100.0, 0.0, 0.0))
        self.assertTrue(verdict["accepted"])
        self.assertEqual(verdict["reason"], pose_gate.REASON_BASELINE)
        self.assertEqual(verdict["state"], "tracking")

    def test_small_steps_advance_baseline(self):
        gate = CorrectionGate()
        verdict = None
        for index in range(20):
            verdict = gate.observe(sample(100.0 + index * 0.1, index * 0.02, 0.0))
            self.assertTrue(verdict["accepted"], verdict)
        self.assertAlmostEqual(verdict["baseline_stamp_s"], 101.9)
        self.assertEqual(gate.stats()["violations"], 0)

    def test_missing_or_wrong_sample_is_rejected(self):
        gate = CorrectionGate()
        self.assertEqual(gate.observe(None)["reason"], pose_gate.REASON_INVALID)
        self.assertEqual(gate.observe({"source_stamp_s": 1.0})["reason"],
                         pose_gate.REASON_INVALID)
        wrong_frames = sample(1.0, 0.0, 0.0, parent="odom", child="base_link")
        self.assertEqual(gate.observe(wrong_frames)["reason"], pose_gate.REASON_INVALID)

    def test_xy_z_and_yaw_keys_are_accepted(self):
        gate = CorrectionGate()
        first = dict(source_stamp_s=10.0, x=0.0, y=0.0, yaw_deg=0.0)
        second = dict(source_stamp_s=10.5, x=0.1, y=0.0, yaw_deg=5.0)
        self.assertTrue(gate.observe(first)["accepted"])
        verdict = gate.observe(second)
        self.assertTrue(verdict["accepted"])
        self.assertAlmostEqual(verdict["step_m"], 0.1, places=6)
        self.assertAlmostEqual(verdict["step_deg"], 5.0, places=6)


class LoopClosureTests(unittest.TestCase):
    def test_moderate_loop_closure_is_accepted(self):
        gate = CorrectionGate()
        gate.observe(sample(200.0, 0.0, 0.0))
        verdict = gate.observe(sample(200.1, 0.15, 0.0))
        self.assertTrue(verdict["accepted"])
        self.assertEqual(verdict["reason"], pose_gate.REASON_OK)
        self.assertLess(verdict["step_m"], gate.step_m)

    def test_yaw_only_closure_within_bounds(self):
        gate = CorrectionGate()
        gate.observe(sample(300.0, 0.0, 0.0, yaw=0.0))
        verdict = gate.observe(sample(300.5, 0.05, 0.0, yaw=8.0))
        self.assertTrue(verdict["accepted"], verdict)
        self.assertAlmostEqual(verdict["step_deg"], 8.0, places=6)


class SingleJumpTests(unittest.TestCase):
    def test_single_12m_jump_is_rejected_but_not_latched(self):
        gate = CorrectionGate()
        gate.observe(sample(400.0, 0.0, 0.0))
        verdict = gate.observe(sample(400.1, 12.0, 0.0))
        self.assertFalse(verdict["accepted"])
        self.assertEqual(verdict["reason"], pose_gate.REASON_STEP)
        self.assertEqual(verdict["state"], "tracking")
        self.assertEqual(verdict["streak"], 1)
        # 下一帧回到基线上：视为一次孤立异常，恢复跟踪。
        recovered = gate.observe(sample(400.2, 0.02, 0.0))
        self.assertTrue(recovered["accepted"], recovered)
        self.assertEqual(recovered["state"], "tracking")

    def test_repeated_jump_latches_suspect(self):
        gate = CorrectionGate()
        gate.observe(sample(500.0, 0.0, 0.0))
        gate.observe(sample(500.1, 12.0, 0.0))
        verdict = gate.observe(sample(500.2, 12.02, 0.0))
        self.assertFalse(verdict["accepted"])
        self.assertEqual(verdict["state"], "suspect")


class RateCreepTests(unittest.TestCase):
    def test_sub_step_creep_is_caught_by_rate_bound(self):
        gate = CorrectionGate()
        gate.observe(sample(600.0, 0.0, 0.0))
        verdict = gate.observe(sample(600.1, 0.4, 0.0))
        self.assertFalse(verdict["accepted"])
        self.assertLess(verdict["step_m"], gate.step_m)
        self.assertEqual(verdict["reason"], pose_gate.REASON_RATE)
        second = gate.observe(sample(600.2, 0.8, 0.0))
        self.assertEqual(second["state"], "suspect")


class ReorderTests(unittest.TestCase):
    def test_duplicate_and_older_stamps_are_ignored(self):
        gate = CorrectionGate()
        gate.observe(sample(700.0, 0.0, 0.0))
        gate.observe(sample(700.1, 0.01, 0.0))
        for stamp in (700.1, 699.9):
            verdict = gate.observe(sample(stamp, 12.0, 0.0))
            self.assertFalse(verdict["accepted"])
            self.assertEqual(verdict["reason"], pose_gate.REASON_REORDERED)
            self.assertEqual(verdict["baseline_stamp_s"], 700.1)
        self.assertEqual(gate.stats()["violations"], 0)


class ResetTriggerTests(unittest.TestCase):
    def test_identity_change_resets_baseline(self):
        gate = CorrectionGate()
        gate.observe(sample(800.0, 0.0, 0.0, identity="map_a"))
        verdict = gate.observe(sample(800.1, 12.0, 0.0, identity="map_b"))
        self.assertTrue(verdict["accepted"])
        self.assertEqual(verdict["reason"], pose_gate.REASON_BASELINE)
        self.assertEqual(verdict["reset_reason"], "map_identity_changed")

    def test_session_change_resets_baseline(self):
        gate = CorrectionGate()
        gate.observe(sample(810.0, 0.0, 0.0, session_id=1))
        verdict = gate.observe(sample(810.1, 12.0, 0.0, session_id=2))
        self.assertTrue(verdict["accepted"])
        self.assertEqual(verdict["reset_reason"], "session_changed")

    def test_clock_discontinuity_resets_baseline(self):
        gate = CorrectionGate()
        gate.observe(sample(820.0, 0.0, 0.0))
        verdict = gate.observe(sample(820.1, 12.0, 0.0, clock_discontinuity=True))
        self.assertTrue(verdict["accepted"])
        self.assertEqual(verdict["reset_reason"], "clock_discontinuity")

    def test_explicit_reset_drops_baseline(self):
        gate = CorrectionGate()
        gate.observe(sample(830.0, 0.0, 0.0))
        gate.reset("operator_resume")
        verdict = gate.observe(sample(830.1, 12.0, 0.0))
        self.assertTrue(verdict["accepted"])
        self.assertEqual(verdict["reason"], pose_gate.REASON_BASELINE)
        self.assertEqual(gate.stats()["last_reset_reason"], "operator_resume")


class ReacquireTests(unittest.TestCase):
    def test_bounded_shift_reacquires_after_three_consistent_frames(self):
        gate = CorrectionGate()
        gate.observe(sample(900.0, 0.0, 0.0))
        for index in (1, 2):
            verdict = gate.observe(sample(900.0 + index * 0.1, 1.2, 0.0))
            self.assertFalse(verdict["accepted"])
        self.assertEqual(verdict["state"], "suspect")
        # 偏移 1.2 m 仍在 reacquire_max_offset_m 内：连续 3 帧自洽后重建基准。
        for index in range(3):
            verdict = gate.observe(sample(900.3 + index * 0.1, 1.2 + index * 0.02, 0.0))
            self.assertEqual(verdict["reason"], pose_gate.REASON_SUSPECT
                             if index < 2 else pose_gate.REASON_REACQUIRED)
        self.assertTrue(verdict["accepted"])
        self.assertEqual(verdict["state"], "tracking")

    def test_large_shift_never_reacquires_automatically(self):
        gate = CorrectionGate()
        gate.observe(sample(910.0, 0.0, 0.0))
        gate.observe(sample(910.1, 12.0, 0.0))
        gate.observe(sample(910.2, 12.0, 0.0))
        for index in range(10):
            verdict = gate.observe(sample(910.3 + index * 0.1, 12.0 + index * 0.01, 0.0))
            self.assertFalse(verdict["accepted"])
            self.assertEqual(verdict["state"], "suspect")
            self.assertGreater(verdict["offset_m"], gate.reacquire_max_offset_m)
        # 只有显式重置（操作者恢复/新地图）才允许接受新位置。
        gate.reset("operator_resume")
        accepted = gate.observe(sample(912.0, 12.1, 0.0))
        self.assertTrue(accepted["accepted"])
        self.assertEqual(accepted["state"], "tracking")

    def test_reacquire_snapshot_reports_progress(self):
        gate = CorrectionGate()
        gate.observe(sample(920.0, 0.0, 0.0))
        gate.observe(sample(920.1, 1.2, 0.0))
        gate.observe(sample(920.2, 1.2, 0.0))
        gate.observe(sample(920.3, 1.21, 0.0))
        snapshot = gate.snapshot()
        self.assertEqual(snapshot["state"], "suspect")
        self.assertEqual(snapshot["reacquire_count"], 1)
        self.assertEqual(snapshot["last_violation_reason"], pose_gate.REASON_STEP)


class ShadowModeTests(unittest.TestCase):
    def test_shadow_accepts_everything_but_reports_decision(self):
        gate = CorrectionGate(shadow=True)
        gate.observe(sample(1000.0, 0.0, 0.0))
        jump = gate.observe(sample(1000.1, 12.0, 0.0))
        self.assertTrue(jump["accepted"])
        self.assertFalse(jump["would_accept"])
        self.assertEqual(jump["reason"], pose_gate.REASON_STEP)
        self.assertAlmostEqual(jump["step_m"], 12.0, places=6)
        # shadow 下基准跟随最新样本，后续统计才反映真实步长分布。
        following = gate.observe(sample(1000.2, 12.02, 0.0))
        self.assertTrue(following["accepted"])
        self.assertTrue(following["would_accept"])
        stats = gate.stats()
        self.assertEqual(stats["samples"], 3)
        self.assertEqual(stats["violations"], 1)
        self.assertAlmostEqual(stats["max_step_m"], 12.0, places=6)
        self.assertAlmostEqual(stats["last_step_m"], 0.02, places=6)
        self.assertEqual(gate.snapshot()["state"], "tracking")

    def test_shadow_never_latches_suspect(self):
        gate = CorrectionGate(shadow=True)
        gate.observe(sample(1010.0, 0.0, 0.0))
        for index in range(5):
            verdict = gate.observe(sample(1010.1 + index * 0.1, 12.0 + index, 0.0))
            self.assertTrue(verdict["accepted"])
        self.assertEqual(gate.snapshot()["state"], "tracking")


class StatsTests(unittest.TestCase):
    def test_percentiles_and_counters(self):
        gate = CorrectionGate()
        gate.observe(sample(1100.0, 0.0, 0.0))
        gate.observe(sample(1100.5, 0.1, 0.0))
        gate.observe(sample(1101.0, 0.2, 0.0))
        stats = gate.stats()
        self.assertEqual(stats["samples"], 3)
        self.assertEqual(stats["violations"], 0)
        self.assertAlmostEqual(stats["last_step_m"], 0.1, places=6)
        self.assertAlmostEqual(stats["max_step_m"], 0.1, places=6)
        self.assertAlmostEqual(stats["p50_step_m"], 0.1, places=6)
        self.assertAlmostEqual(stats["p99_step_m"], 0.1, places=6)


class PoseStepGateTests(unittest.TestCase):
    def test_budget_formula(self):
        self.assertAlmostEqual(pose_gate.pose_step_budget(0.1), 0.15 + 2.0 * 0.1)
        self.assertAlmostEqual(pose_gate.pose_step_budget(0.0), 0.15)
        self.assertAlmostEqual(pose_gate.pose_step_budget(-1.0), 0.15)

    def test_second_layer_rejects_map_pose_jump(self):
        gate = PoseStepGate()
        self.assertTrue(gate.observe(dict(source_stamp_s=1200.0, xyz=(0.0, 0.0, 0.0)))["accepted"])
        self.assertTrue(gate.observe(dict(source_stamp_s=1200.1, xyz=(0.1, 0.0, 0.0)))["accepted"])
        jump = gate.observe(dict(source_stamp_s=1200.2, xyz=(12.0, 0.0, 0.0)))
        self.assertFalse(jump["accepted"])
        self.assertEqual(jump["reason"], pose_gate.REASON_POSE_STEP)
        # 保持上一个好样本，因此后续样本持续被拒（fail closed）。
        following = gate.observe(dict(source_stamp_s=1200.3, xyz=(12.01, 0.0, 0.0)))
        self.assertFalse(following["accepted"])
        self.assertEqual(gate.stats()["violations"], 2)
        gate.reset("operator_resume")
        accepted = gate.observe(dict(source_stamp_s=1200.4, xyz=(12.01, 0.0, 0.0)))
        self.assertTrue(accepted["accepted"])

    def test_second_layer_ignores_reordered_stamps(self):
        gate = PoseStepGate()
        gate.observe(dict(source_stamp_s=1300.0, xyz=(0.0, 0.0, 0.0)))
        verdict = gate.observe(dict(source_stamp_s=1300.0, xyz=(12.0, 0.0, 0.0)))
        self.assertFalse(verdict["accepted"])
        self.assertEqual(verdict["reason"], pose_gate.REASON_POSE_REORDERED)
        self.assertEqual(gate.stats()["violations"], 0)

    def test_second_layer_shadow_mode(self):
        gate = PoseStepGate(shadow=True)
        gate.observe(dict(source_stamp_s=1400.0, xyz=(0.0, 0.0, 0.0)))
        jump = gate.observe(dict(source_stamp_s=1400.1, xyz=(12.0, 0.0, 0.0)))
        self.assertTrue(jump["accepted"])
        self.assertFalse(jump["would_accept"])
        self.assertEqual(jump["reason"], pose_gate.REASON_POSE_STEP)


class MapOdomConsistencyTests(unittest.TestCase):
    def _sample(self, stamp, map_xy, odom_xy):
        return dict(source_stamp_s=stamp, map_xyz=(map_xy[0], map_xy[1], 0.0),
                    odom_xyz=(odom_xy[0], odom_xy[1], 0.0))

    def test_consistent_motion_is_accepted(self):
        gate = MapOdomConsistencyGate()
        for index in range(20):
            verdict = gate.observe(self._sample(1500.0 + index * 0.1,
                                                (index * 0.05, 0.0),
                                                (index * 0.05, 0.0)))
            self.assertTrue(verdict["accepted"], verdict)
        self.assertEqual(gate.stats()["violations"], 0)

    def test_smooth_drift_is_caught_inside_the_window(self):
        """12 m over 5 s = 2.4 m/s map vs 1.0 m/s odom: no single step exceeds 0.5 m."""
        gate = MapOdomConsistencyGate()
        step_gate = PoseStepGate()
        flagged = None
        for index in range(11):
            stamp = 1600.0 + index * 0.1
            map_x = index * 0.24
            # 逐帧门禁看不到这次漂移：每帧 0.24 m 仍在 0.35 m 预算内。
            step_verdict = step_gate.observe(dict(source_stamp_s=stamp,
                                                  xyz=(map_x, 0.0, 0.0)))
            self.assertTrue(step_verdict["accepted"], step_verdict)
            verdict = gate.observe(self._sample(stamp, (map_x, 0.0),
                                                (index * 0.10, 0.0)))
            if flagged is None and not verdict["accepted"]:
                flagged = index
        self.assertIsNotNone(flagged, "窗口一致性检查未发现平滑漂移")
        self.assertEqual(verdict["reason"], pose_gate.REASON_MAP_ODOM_DRIFT)
        self.assertGreater(verdict["offset_m"], 0.5)

    def test_bounded_genuine_closure_is_tolerated(self):
        gate = MapOdomConsistencyGate()
        for index in range(11):
            map_x = index * 0.05 + (0.3 if index >= 5 else 0.0)
            verdict = gate.observe(self._sample(1700.0 + index * 0.1,
                                                (map_x, 0.0),
                                                (index * 0.05, 0.0)))
            self.assertTrue(verdict["accepted"], verdict)
        self.assertEqual(gate.stats()["violations"], 0)

    def test_window_pending_until_enough_samples(self):
        gate = MapOdomConsistencyGate()
        verdict = gate.observe(self._sample(1800.0, (0.0, 0.0), (0.0, 0.0)))
        self.assertEqual(verdict["reason"], pose_gate.REASON_WINDOW_PENDING)
        self.assertTrue(verdict["accepted"])

    def test_reordered_stamp_is_ignored(self):
        gate = MapOdomConsistencyGate()
        gate.observe(self._sample(1900.0, (0.0, 0.0), (0.0, 0.0)))
        verdict = gate.observe(self._sample(1900.0, (12.0, 0.0), (0.0, 0.0)))
        self.assertFalse(verdict["accepted"])
        self.assertEqual(verdict["reason"], pose_gate.REASON_POSE_REORDERED)
        self.assertEqual(gate.stats()["violations"], 0)

    def test_shadow_reports_without_blocking(self):
        gate = MapOdomConsistencyGate(shadow=True)
        for index in range(11):
            verdict = gate.observe(self._sample(2000.0 + index * 0.1,
                                                (index * 0.24, 0.0),
                                                (index * 0.10, 0.0)))
            self.assertTrue(verdict["accepted"])
        self.assertFalse(verdict["would_accept"])
        self.assertEqual(verdict["reason"], pose_gate.REASON_MAP_ODOM_DRIFT)
        self.assertGreater(gate.stats()["violations"], 0)

    def test_reset_clears_the_window(self):
        gate = MapOdomConsistencyGate()
        for index in range(11):
            gate.observe(self._sample(2100.0 + index * 0.1,
                                      (index * 0.24, 0.0), (index * 0.10, 0.0)))
        gate.reset("map_identity_changed")
        verdict = gate.observe(self._sample(2101.5, (0.0, 0.0), (0.0, 0.0)))
        self.assertEqual(verdict["reason"], pose_gate.REASON_WINDOW_PENDING)
        self.assertEqual(gate.stats()["last_reset_reason"], "map_identity_changed")


class Python27SyntaxTests(unittest.TestCase):
    """ROUTE: ROS Melodic ingress 以 /usr/bin/python (2.7) 运行本模块。"""

    def test_module_avoids_python3_only_syntax(self):
        source = SOURCE.read_text(encoding="utf-8")
        tree = ast.parse(source)
        for node in ast.walk(tree):
            self.assertNotIsInstance(node, ast.JoinedStr)
            self.assertNotIsInstance(node, ast.AnnAssign)
            if isinstance(node, ast.FunctionDef):
                self.assertIsNone(node.returns, node.name)
                arguments = list(node.args.args) + list(node.args.kwonlyargs)
                for argument in arguments:
                    self.assertIsNone(argument.annotation, node.name)
        self.assertNotIn("math.isfinite", source)


if __name__ == "__main__":
    unittest.main()