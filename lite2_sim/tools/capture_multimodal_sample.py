"""Capture one offline MuJoCo LiDAR+depth input sample for replay tests."""

import argparse
import json
import math
import sys
from pathlib import Path

import mujoco
import numpy as np

PROJECT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT))
sys.path.insert(0, str(PROJECT / "controllers/sensor_capture"))

from mujoco_depth import DEFAULT_CONFIG, MujocoDepthAdapter
from mujoco_navigation import configure_navigation
from navigation_core.contracts import MotionObservation
from navigation_core.grid import OccupancyGrid
from navigation_core.multimodal import (MultimodalNavigationEncoder,
                                        save_observation)
from navigation_core.session import NavigationSession
from navigation_core.terrain import TerrainGrid, project_cloud
from navigation_core.mujoco_adapter import MujocoLidarObservationAdapter
from tools.prepare_mujoco import build_scene


def capture(output, seed=8041, config_path=DEFAULT_CONFIG):
    config = json.loads((PROJECT / "config/sensor_lab.json").read_text(encoding="utf-8"))
    config["calibration_board"]["position_m"] = [30, 30, 0.55]
    config["obstacles"] = []
    configure_navigation(config, "sensor_lab", seed=seed)
    scene_dir = Path(output) / "scene_build"
    scene_dir.mkdir(parents=True, exist_ok=True)
    model, data, _ = build_scene(config, "sensor_lab", scene_dir)
    mujoco.mj_resetData(model, data)
    for name, target in config["joint_positions_rad"].items():
        joint = model.joint(name)
        data.qpos[joint.qposadr[0]] = target
        data.ctrl[model.actuator(name + "_servo").id] = target
    mujoco.mj_forward(model, data)
    grid = TerrainGrid(config["field_size_m"], config["navigation"]["grid_resolution_m"],
                       config["navigation"])
    start = config["robot_position_m"]
    session = NavigationSession(config, [start[0], start[1], 0.0], grid)
    motion = MotionObservation(data.time, 0.0, 0.0)
    session.motion = motion
    lidar = MujocoLidarObservationAdapter(
        model, data, config["lidar"], start[2] + config["lidar"]["mount_xyz_m"][2])
    lidar_observation = lidar.read(data.time)
    session.observe(project_cloud(lidar.raw, config["lidar"], motion,
                                  start[2] + motion.ground_height_m))
    adapter = MujocoDepthAdapter(model, data, config_path, seed=seed)
    try:
        frame = adapter.read(data.time)
        if frame is None:
            # Advance simulation time without issuing a velocity command so the
            # configured sensor latency elapses before the first frame is read.
            target_time = float(json.loads(Path(config_path).read_text(encoding="utf-8"))["latency_s"])
            while data.time + model.opt.timestep <= target_time + 1e-9:
                mujoco.mj_step(model, data)
            frame = adapter.read(data.time)
        if frame is None:
            raise RuntimeError("Configured first depth frame was not delivered")
        session.motion = MotionObservation(data.time, 0.0, 0.0)
        encoder = MultimodalNavigationEncoder()
        observation = encoder.encode_session(
            session, data.time, frame, clock_id="mujoco_sim",
            session_id="depth_sample_seed_%d" % seed,
            map_version="scan_%d" % session.grid.scan_count)
        encoded = encoder.encode(observation)
        output = Path(output)
        output.mkdir(parents=True, exist_ok=True)
        save_observation(output / "navigation_observation_v2.npz", observation)
        np.save(output / "encoded_v2.npy", encoded, allow_pickle=False)
        decision = observation.to_decision_observation(session)
        result = {
            "schema_version": observation.schema_version,
            "encoder_version": observation.encoder_version,
            "simulation_timestamp_s": observation.timestamp_s,
            "lidar_timestamp_s": lidar_observation.timestamp_s,
            "depth_timestamp_s": frame.timestamp_s,
            "depth_available_at_s": frame.available_at_s,
            "depth_frame_id": frame.frame_id,
            "depth_shape_hw": list(frame.shape),
            "depth_unit": frame.unit,
            "depth_status": frame.status,
            "depth_valid_fraction": frame.valid_fraction,
            "depth_range_m": [frame.min_depth_m, frame.max_depth_m],
            "intrinsics_px": frame.intrinsics.tolist(),
            "T_body_optical": frame.T_body_optical.tolist(),
            "extrinsics_version": frame.extrinsics_version,
            "calibration_status": frame.calibration_status,
            "sensor_model_status": frame.metadata.get("noise_model_status"),
            "lidar_feature_dimension": len(observation.lidar_only_features),
            "multimodal_feature_dimension": int(encoded.shape[0]),
            "decision_observation_schema_version": decision.schema_version,
            "actor_truth_input": False,
            "data_files": ["navigation_observation_v2.npz", "navigation_observation_v2.json",
                           "encoded_v2.npy"],
        }
        (output / "sample_manifest.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
        return result
    finally:
        adapter.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--seed", type=int, default=8041)
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    args = parser.parse_args()
    print(json.dumps(capture(args.out, args.seed, args.config), indent=2))


if __name__ == "__main__":
    main()
