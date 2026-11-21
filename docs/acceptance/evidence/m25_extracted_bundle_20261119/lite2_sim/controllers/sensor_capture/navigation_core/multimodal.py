"""Versioned LiDAR-plus-depth observation packaging and feature encoding."""

import hashlib
import json
import math
from pathlib import Path

import numpy as np

from navigation_core.contracts import NavigationDecisionObservation
from navigation_core.depth import DepthObservation
from navigation_core.local_policy import LocalObservationEncoder


SCHEMA_VERSION = 2
ENCODER_VERSION = "local_nav_v2_depth_mean_valid_9x16"
DEPTH_POOL_SHAPE = (9, 16)


class MultimodalNavigationObservation(object):
    """Immutable-by-convention snapshot for a single synchronized decision."""

    __slots__ = ("timestamp_s", "clock_id", "session_id", "lidar_only_features", "depth",
                 "local_goal_body_m", "velocity_body_m_s_rad_s", "map_version",
                 "lidar_frame_id", "extrinsics_version", "validity", "metadata",
                 "schema_version", "encoder_version")

    def __init__(self, timestamp_s, clock_id, session_id, lidar_only_features, depth,
                 local_goal_body_m=(0.0, 0.0), velocity_body_m_s_rad_s=(0.0, 0.0),
                 map_version=None, lidar_frame_id="base_link", extrinsics_version=None,
                 validity=None, metadata=None, schema_version=SCHEMA_VERSION,
                 encoder_version=ENCODER_VERSION):
        features = np.asarray(lidar_only_features, dtype=np.float32)
        if features.shape != (LocalObservationEncoder.dimension,) or not np.isfinite(features).all():
            raise ValueError("LiDAR-only feature vector must be finite and have dimension 2997")
        if not isinstance(depth, DepthObservation):
            raise TypeError("depth must be a DepthObservation")
        goal = tuple(float(value) for value in local_goal_body_m)
        velocity = tuple(float(value) for value in velocity_body_m_s_rad_s)
        if len(goal) != 2 or not all(math.isfinite(value) for value in goal):
            raise ValueError("local_goal_body_m must contain two finite values")
        if len(velocity) != 2 or not all(math.isfinite(value) for value in velocity):
            raise ValueError("velocity_body_m_s_rad_s must contain two finite values")
        timestamp_s = float(timestamp_s)
        if not math.isfinite(timestamp_s):
            raise ValueError("Multimodal timestamp must be finite")
        if int(schema_version) != SCHEMA_VERSION:
            raise ValueError("Unsupported multimodal schema version")
        self.timestamp_s = timestamp_s
        self.clock_id, self.session_id = str(clock_id), str(session_id)
        self.lidar_only_features = features.copy()
        self.depth = depth
        self.local_goal_body_m, self.velocity_body_m_s_rad_s = goal, velocity
        self.map_version = None if map_version is None else str(map_version)
        self.lidar_frame_id = str(lidar_frame_id)
        self.extrinsics_version = (None if extrinsics_version is None else str(extrinsics_version))
        self.validity = dict(validity or {})
        self.metadata = dict(metadata or {})
        self.schema_version = SCHEMA_VERSION
        self.encoder_version = str(encoder_version)

    def to_decision_observation(self, session, path_version=None):
        motion = session.motion
        lidar = session.last_observation
        valid = {"pose_map": True, "lidar": bool(lidar is not None and lidar.valid),
                 "depth": bool(self.depth.valid), "depth_status": self.depth.status}
        valid.update(self.validity)
        return NavigationDecisionObservation(
            timestamp_s=self.timestamp_s, clock_id=self.clock_id, session_id=self.session_id,
            pose_map=session.pose, map_frame_id="map", pose_odom=session.odom_pose,
            odom_frame_id="odom", velocity_body=(0.0, 0.0) if motion is None else
                (motion.linear_x_m_s, motion.angular_z_rad_s), map_grid=session.grid,
            map_version=self.map_version, path=session.plan.path,
            path_frame_id="map", goal=session.goal, lidar=lidar, depth=self.depth,
            validity=valid, metadata={"schema_version": self.schema_version,
                                      "encoder_version": self.encoder_version,
                                      "extrinsics_version": self.extrinsics_version,
                                      "multimodal_metadata": self.metadata},
            pose_map_timestamp_s=self.timestamp_s, pose_map_valid=True,
            pose_odom_timestamp_s=self.timestamp_s, pose_odom_valid=True,
            map_resolution_m=session.grid.resolution,
            map_origin=(session.grid.x_min, session.grid.y_min, 0.0),
            path_version=path_version, lidar_timestamp_s=None if lidar is None else lidar.timestamp_s,
            depth_timestamp_s=self.depth.timestamp_s, schema_version=self.schema_version,
            encoder_version=self.encoder_version, extrinsics_version=self.extrinsics_version)


class MultimodalNavigationEncoder(object):
    """Append pooled metric depth and valid fraction to the unchanged 2997-vector."""

    def __init__(self, depth_pool_shape=DEPTH_POOL_SHAPE, max_depth_age_s=0.25):
        self.depth_pool_shape = tuple(int(value) for value in depth_pool_shape)
        if len(self.depth_pool_shape) != 2 or min(self.depth_pool_shape) < 1:
            raise ValueError("depth_pool_shape must contain two positive integers")
        self.max_depth_age_s = float(max_depth_age_s)
        if not math.isfinite(self.max_depth_age_s) or self.max_depth_age_s < 0:
            raise ValueError("max_depth_age_s must be finite and non-negative")
        self.version = ENCODER_VERSION
        self.dimension = LocalObservationEncoder.dimension + 2 * int(np.prod(self.depth_pool_shape))

    @staticmethod
    def _pool(depth, valid, output_shape):
        height, width = depth.shape
        out_h, out_w = output_shape
        if height % out_h or width % out_w:
            raise ValueError("Depth image dimensions must be divisible by the configured pool shape")
        block_h, block_w = height // out_h, width // out_w
        values = depth.reshape(out_h, block_h, out_w, block_w)
        masks = valid.reshape(out_h, block_h, out_w, block_w)
        counts = masks.sum(axis=(1, 3)).astype(np.float32)
        sums = np.where(masks, values, 0.0).sum(axis=(1, 3), dtype=np.float32)
        means = np.divide(sums, counts, out=np.full_like(sums, np.nan), where=counts > 0)
        fractions = counts / float(block_h * block_w)
        return means, fractions

    def encode(self, observation):
        if not isinstance(observation, MultimodalNavigationObservation):
            raise TypeError("observation must be a MultimodalNavigationObservation")
        depth = observation.depth
        fresh = (observation.timestamp_s + 1e-9 >= depth.available_at_s and
                 observation.timestamp_s - depth.timestamp_s <= self.max_depth_age_s)
        valid = depth.valid_mask.copy() & bool(depth.valid and fresh)
        valid &= np.isfinite(depth.depth_m)
        valid &= (depth.depth_m >= depth.min_depth_m) & (depth.depth_m <= depth.max_depth_m)
        means, fractions = self._pool(depth.depth_m, valid, self.depth_pool_shape)
        normalized = np.ones_like(means, dtype=np.float32)
        good = np.isfinite(means)
        normalized[good] = 2.0 * ((means[good] - depth.min_depth_m) /
                                  (depth.max_depth_m - depth.min_depth_m)) - 1.0
        result = np.concatenate((observation.lidar_only_features,
                                 normalized.ravel(), fractions.ravel())).astype(np.float32)
        if result.shape != (self.dimension,) or not np.isfinite(result).all():
            raise ValueError("Multimodal encoder emitted a nonfinite or incorrectly sized vector")
        return np.clip(result, -1.0, 1.0)

    def encode_session(self, session, now_s, depth, base_encoder=None, clock_id="mujoco_sim",
                       session_id="navigation_session", map_version=None):
        base_encoder = base_encoder or LocalObservationEncoder()
        base = base_encoder.encode(session, now_s)
        motion = session.motion
        velocity = (0.0, 0.0) if motion is None else (motion.linear_x_m_s, motion.angular_z_rad_s)
        goal_features = base[2988:2990]
        goal_body = (float(goal_features[0] * 1.5), float(goal_features[1] * 1.5))
        lidar = session.last_observation
        validity = {"lidar_valid": bool(lidar is not None and lidar.valid),
                    "depth_valid": bool(depth.valid), "depth_status": depth.status}
        return MultimodalNavigationObservation(
            timestamp_s=now_s, clock_id=clock_id, session_id=session_id,
            lidar_only_features=base, depth=depth, local_goal_body_m=goal_body,
            velocity_body_m_s_rad_s=velocity, map_version=map_version,
            lidar_frame_id="base_link", extrinsics_version=depth.extrinsics_version,
            validity=validity,
            metadata={"lidar_timestamp_s": None if lidar is None else lidar.timestamp_s,
                      "depth_timestamp_s": depth.timestamp_s,
                      "depth_available_at_s": depth.available_at_s,
                      "depth_age_s": depth.age_s(now_s), "depth_status": depth.status})


def save_observation(path, observation):
    path = Path(path)
    if path.suffix.lower() != ".npz":
        raise ValueError("Observation archive path must end in .npz")
    path.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(path, lidar_only_features=observation.lidar_only_features,
                        depth_m=observation.depth.depth_m,
                        depth_valid=observation.depth.valid_mask)
    calibration = {"intrinsics": None if observation.depth.intrinsics is None else observation.depth.intrinsics.tolist(),
                   "T_body_optical": None if observation.depth.T_body_optical is None else observation.depth.T_body_optical.tolist()}
    metadata = {"schema_version": observation.schema_version,
                "encoder_version": observation.encoder_version,
                "timestamp_s": observation.timestamp_s, "clock_id": observation.clock_id,
                "session_id": observation.session_id, "local_goal_body_m": observation.local_goal_body_m,
                "velocity_body_m_s_rad_s": observation.velocity_body_m_s_rad_s,
                "map_version": observation.map_version, "lidar_frame_id": observation.lidar_frame_id,
                "extrinsics_version": observation.extrinsics_version,
                "validity": observation.validity, "metadata": observation.metadata,
                "depth": {"timestamp_s": observation.depth.timestamp_s,
                          "available_at_s": observation.depth.available_at_s,
                          "frame_id": observation.depth.frame_id, "valid": observation.depth.valid,
                          "status": observation.depth.status, "unit": observation.depth.unit,
                          "min_depth_m": observation.depth.min_depth_m,
                          "max_depth_m": observation.depth.max_depth_m,
                          "extrinsics_version": observation.depth.extrinsics_version,
                          "calibration_status": observation.depth.calibration_status,
                          "metadata": observation.depth.metadata, **calibration}}
    metadata["arrays_sha256"] = hashlib.sha256(path.read_bytes()).hexdigest()
    path.with_suffix(".json").write_text(json.dumps(metadata, indent=2), encoding="utf-8")
    return path


def load_observation(path):
    path = Path(path)
    metadata = json.loads(path.with_suffix(".json").read_text(encoding="utf-8"))
    if metadata.get("schema_version") != SCHEMA_VERSION:
        raise ValueError("Unsupported saved multimodal schema version")
    if hashlib.sha256(path.read_bytes()).hexdigest() != metadata.get("arrays_sha256"):
        raise ValueError("Saved observation array checksum mismatch")
    with np.load(path, allow_pickle=False) as arrays:
        lidar_features = arrays["lidar_only_features"].copy()
        depth_m = arrays["depth_m"].copy()
        depth_valid = arrays["depth_valid"].copy()
    saved_depth = metadata["depth"]
    depth = DepthObservation(
        depth_m=depth_m, valid_mask=depth_valid, timestamp_s=saved_depth["timestamp_s"],
        available_at_s=saved_depth["available_at_s"], frame_id=saved_depth["frame_id"],
        valid=saved_depth["valid"], status=saved_depth["status"], unit=saved_depth["unit"],
        min_depth_m=saved_depth["min_depth_m"], max_depth_m=saved_depth["max_depth_m"],
        intrinsics=saved_depth["intrinsics"], T_body_optical=saved_depth["T_body_optical"],
        extrinsics_version=saved_depth["extrinsics_version"],
        calibration_status=saved_depth["calibration_status"], metadata=saved_depth["metadata"])
    return MultimodalNavigationObservation(
        timestamp_s=metadata["timestamp_s"], clock_id=metadata["clock_id"],
        session_id=metadata["session_id"], lidar_only_features=lidar_features, depth=depth,
        local_goal_body_m=metadata["local_goal_body_m"],
        velocity_body_m_s_rad_s=metadata["velocity_body_m_s_rad_s"],
        map_version=metadata.get("map_version"), lidar_frame_id=metadata["lidar_frame_id"],
        extrinsics_version=metadata.get("extrinsics_version"), validity=metadata["validity"],
        metadata=metadata["metadata"], schema_version=metadata["schema_version"],
        encoder_version=metadata["encoder_version"])
