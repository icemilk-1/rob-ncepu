"""P4.1 depth validity, versioning, encoding, archive and runtime render tests."""

import json
from pathlib import Path
import sys
import tempfile
import unittest

import mujoco
import numpy as np

PROJECT = Path(__file__).resolve().parents[1]
ROOT = PROJECT.parent
sys.path[:0] = [str(PROJECT), str(PROJECT / "controllers/sensor_capture")]

from mujoco_depth import DEFAULT_CONFIG, MujocoDepthAdapter
from navigation_core.contracts import NavigationDecisionObservation
from navigation_core.depth import DepthObservation
from navigation_core.local_policy import LocalObservationEncoder
from navigation_core.multimodal import (MultimodalNavigationEncoder,
                                        MultimodalNavigationObservation,
                                        load_observation, save_observation)
from mujoco_navigation import configure_navigation
from tools.prepare_mujoco import build_scene


def synthetic_observation(timestamp=1.0, depth_timestamp=1.0, available_at=1.0):
    depth_values = np.full((45, 80), 2.0, dtype=np.float32)
    valid = np.ones((45, 80), dtype=bool)
    valid[:5] = False
    depth_values[~valid] = np.nan
    frame = DepthObservation(depth_values, valid, depth_timestamp, available_at,
                             "front_camera_optical", intrinsics=np.eye(3),
                             T_body_optical=np.eye(4), extrinsics_version="test_v1")
    return MultimodalNavigationObservation(timestamp, "test_clock", "session_1",
                                           np.zeros(LocalObservationEncoder.dimension, np.float32),
                                           frame, validity={"lidar_valid": True})


class MultimodalObservationTests(unittest.TestCase):
    def test_depth_contract_rejects_shape_unit_and_validity_mismatch(self):
        with self.assertRaisesRegex(ValueError, "equally shaped"):
            DepthObservation(np.zeros((2, 2)), np.ones((2, 3)), 1, 1, "camera")
        with self.assertRaisesRegex(ValueError, "metres"):
            DepthObservation(np.ones((2, 2)), np.ones((2, 2)), 1, 1, "camera", unit="mm")
        with self.assertRaisesRegex(ValueError, "cannot be marked valid"):
            DepthObservation(np.full((2, 2), np.nan), np.ones((2, 2)), 1, 1, "camera")

    def test_v1_dimension_is_unchanged_and_v2_shape_and_staleness_are_explicit(self):
        self.assertEqual(LocalObservationEncoder.dimension, 2997)
        encoder = MultimodalNavigationEncoder()
        observation = synthetic_observation()
        features = encoder.encode(observation)
        self.assertEqual(features.shape, (3285,))
        self.assertTrue(np.isfinite(features).all())
        self.assertTrue(np.all((-1.0 <= features) & (features <= 1.0)))
        stale = encoder.encode(synthetic_observation(timestamp=2.0, depth_timestamp=1.0, available_at=1.0))
        self.assertTrue(np.all(stale[-144:] == 0.0))
        self.assertTrue(np.all(stale[-288:-144] == 1.0))

    def test_multimodal_archive_round_trip_and_checksum(self):
        observation = synthetic_observation()
        with tempfile.TemporaryDirectory(dir=str(ROOT / "lite2_sim")) as temporary:
            path = Path(temporary) / "snapshot.npz"
            save_observation(path, observation)
            loaded = load_observation(path)
            encoder = MultimodalNavigationEncoder()
            self.assertTrue(np.array_equal(encoder.encode(observation), encoder.encode(loaded)))
            self.assertEqual(loaded.depth.frame_id, "front_camera_optical")
            self.assertEqual(loaded.depth.extrinsics_version, "test_v1")
            path.write_bytes(path.read_bytes() + b"tamper")
            with self.assertRaisesRegex(ValueError, "checksum"):
                load_observation(path)

    def test_navigation_decision_schema_is_backward_compatible_and_versioned(self):
        legacy = NavigationDecisionObservation(timestamp_s=1, clock_id="legacy", session_id="old")
        self.assertEqual(legacy.schema_version, 1)
        self.assertIsNone(legacy.encoder_version)
        observation = synthetic_observation()
        decision = NavigationDecisionObservation(timestamp_s=1, clock_id="sim", session_id="new",
                                                 depth=observation.depth, depth_timestamp_s=1.0,
                                                 schema_version=2,
                                                 encoder_version="local_nav_v2_depth_mean_valid_9x16",
                                                 extrinsics_version="sim_assumed_front_camera_v1")
        self.assertEqual(decision.depth_timestamp_s, 1.0)
        self.assertEqual(decision.schema_version, 2)
        self.assertTrue(decision.encoder_version.endswith("9x16"))

    def test_mujoco_depth_runtime_shapes_latency_range_and_seed_determinism(self):
        config = json.loads((PROJECT / "config/sensor_lab.json").read_text(encoding="utf-8"))
        config["calibration_board"]["position_m"] = [30, 30, 0.55]
        config["obstacles"] = []
        configure_navigation(config, "sensor_lab")
        with tempfile.TemporaryDirectory(dir=str(ROOT / "lite2_sim")) as temporary:
            model, data, _ = build_scene(config, "sensor_lab", temporary)
            mujoco.mj_resetData(model, data)
            mujoco.mj_forward(model, data)
            settings = json.loads(DEFAULT_CONFIG.read_text(encoding="utf-8"))
            settings.update(noise_std_m=0.0, quantization_m=0.0, hole_probability=0.0,
                            frame_dropout_probability=0.0, latency_s=0.05)
            first = MujocoDepthAdapter(model, data, settings, seed=991)
            second = MujocoDepthAdapter(model, data, settings, seed=991)
            try:
                self.assertIsNone(first.read(0.0))
                self.assertIsNone(second.read(0.0))
                data.time = 0.05
                frame_a, frame_b = first.read(0.05), second.read(0.05)
                self.assertIsNotNone(frame_a)
                self.assertIsNotNone(frame_b)
                self.assertEqual(frame_a.shape, (45, 80))
                self.assertEqual(frame_a.timestamp_s, 0.0)
                self.assertEqual(frame_a.available_at_s, 0.05)
                self.assertEqual(frame_a.unit, "m")
                self.assertTrue(frame_a.valid)
                self.assertTrue(np.array_equal(frame_a.valid_mask, frame_b.valid_mask))
                self.assertTrue(np.array_equal(frame_a.depth_m, frame_b.depth_m, equal_nan=True))
                values = frame_a.depth_m[frame_a.valid_mask]
                self.assertTrue(np.all(values >= settings["min_depth_m"]))
                self.assertTrue(np.all(values <= settings["max_depth_m"]))
            finally:
                first.close()
                second.close()

            # Verify synthetic noise, per-pixel holes and whole-frame dropout.
            noisy = dict(settings, noise_std_m=0.008, quantization_m=0.001,
                         hole_probability=0.015, frame_dropout_probability=0.0,
                         latency_s=0.0)
            noisy_a = MujocoDepthAdapter(model, data, noisy, seed=114)
            noisy_b = MujocoDepthAdapter(model, data, noisy, seed=114)
            try:
                frame_a, frame_b = noisy_a.read(0.05), noisy_b.read(0.05)
                self.assertTrue(np.array_equal(frame_a.valid_mask, frame_b.valid_mask))
                self.assertTrue(np.array_equal(frame_a.depth_m, frame_b.depth_m, equal_nan=True))
                self.assertLess(frame_a.valid_fraction, 1.0)
                common = frame_a.valid_mask & np.isfinite(frame_a.depth_m)
                self.assertTrue(np.any(np.abs(frame_a.depth_m[common] -
                                             frame_b.depth_m[common]) < 1e-6))
                clean_values = first.latest.depth_m[common]
                self.assertTrue(np.any(np.abs(frame_a.depth_m[common] - clean_values) > 0.002))
            finally:
                noisy_a.close()
                noisy_b.close()

            hole_settings = dict(settings, noise_std_m=0.0, quantization_m=0.0,
                                 hole_probability=1.0, frame_dropout_probability=0.0,
                                 latency_s=0.0)
            hole_adapter = MujocoDepthAdapter(model, data, hole_settings, seed=115)
            try:
                hole_frame = hole_adapter.read(0.05)
                self.assertFalse(hole_frame.valid)
                self.assertEqual(hole_frame.status, "no_valid_pixels")
                self.assertEqual(hole_frame.valid_fraction, 0.0)
            finally:
                hole_adapter.close()

            dropout_settings = dict(settings, noise_std_m=0.0, quantization_m=0.0,
                                    hole_probability=0.0, frame_dropout_probability=1.0,
                                    latency_s=0.0)
            dropout_adapter = MujocoDepthAdapter(model, data, dropout_settings, seed=116)
            try:
                dropped = dropout_adapter.read(0.05)
                self.assertFalse(dropped.valid)
                self.assertEqual(dropped.status, "frame_dropout")
            finally:
                dropout_adapter.close()
