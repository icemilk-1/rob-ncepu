"""Runtime MuJoCo depth camera with explicit, configurable sensor perturbations."""

import json
import math
from pathlib import Path

import mujoco
import numpy as np

from navigation_core.depth import DepthObservation


DEFAULT_CONFIG = Path(__file__).resolve().parent / "config/depth_camera_sim.json"


class MujocoDepthAdapter(object):
    """Capture and timestamp a low-resolution depth stream using simulation time."""

    def __init__(self, model, data, settings=None, seed=None):
        self.model, self.data = model, data
        if settings is None:
            settings = json.loads(DEFAULT_CONFIG.read_text(encoding="utf-8"))
        elif isinstance(settings, (str, Path)):
            settings = json.loads(Path(settings).read_text(encoding="utf-8"))
        self.settings = dict(settings)
        self._validate_settings()
        self.camera_id = model.camera(self.settings["camera_name"]).id
        self.width, self.height = int(self.settings["width"]), int(self.settings["height"])
        self.period_s = 1.0 / float(self.settings["rate_hz"])
        self.latency_s = float(self.settings["latency_s"])
        self.rng = np.random.default_rng(int(self.settings["random_seed"] if seed is None else seed))
        self.next_capture_s = -math.inf
        self.pending = []
        self.latest = None
        self.renderer = mujoco.Renderer(model, height=self.height, width=self.width)
        self.renderer.enable_depth_rendering()
        native = self.settings["native_calibration"]
        self.intrinsics = np.array([
            [float(native["fx_px"]) * self.width / float(native["width"]), 0.0,
             float(native["cx_px"]) * self.width / float(native["width"])],
            [0.0, float(native["fy_px"]) * self.height / float(native["height"]),
             float(native["cy_px"]) * self.height / float(native["height"])],
            [0.0, 0.0, 1.0]], dtype=np.float64)
        self.T_body_optical = np.eye(4, dtype=np.float64)
        self.T_body_optical[:3, :3] = np.asarray(
            self.settings["R_body_optical_row_major"], dtype=np.float64).reshape(3, 3)
        self.T_body_optical[:3, 3] = np.asarray(self.settings["mount_position_body_m"], dtype=np.float64)

    def _validate_settings(self):
        required = ("camera_name", "frame_id", "width", "height", "native_calibration",
                    "min_depth_m", "max_depth_m", "depth_unit", "rate_hz", "latency_s",
                    "noise_std_m", "quantization_m", "hole_probability",
                    "frame_dropout_probability", "random_seed", "extrinsics_version",
                    "calibration_status", "mount_position_body_m", "R_body_optical_row_major")
        missing = [key for key in required if key not in self.settings]
        if missing:
            raise ValueError("Depth camera config missing: " + ", ".join(missing))
        if self.settings["depth_unit"] != "m":
            raise ValueError("MuJoCo depth adapter outputs metres only")
        if min(int(self.settings["width"]), int(self.settings["height"])) < 1:
            raise ValueError("Depth camera resolution must be positive")
        if float(self.settings["rate_hz"]) <= 0 or float(self.settings["latency_s"]) < 0:
            raise ValueError("Depth rate must be positive and latency non-negative")
        if not (0 <= float(self.settings["hole_probability"]) <= 1 and
                0 <= float(self.settings["frame_dropout_probability"]) <= 1):
            raise ValueError("Depth dropout probabilities must be in [0,1]")
        if float(self.settings["noise_std_m"]) < 0 or float(self.settings["quantization_m"]) < 0:
            raise ValueError("Depth noise and quantization must be non-negative")
        calibration = self.settings["native_calibration"]
        for key in ("width", "height", "fx_px", "fy_px", "cx_px", "cy_px"):
            if key not in calibration or not math.isfinite(float(calibration[key])):
                raise ValueError("Depth native calibration is incomplete")

    def read(self, simulation_time_s=None):
        now = float(self.data.time if simulation_time_s is None else simulation_time_s)
        if not math.isfinite(now):
            raise ValueError("Simulation timestamp must be finite")
        if now + 1e-9 >= self.next_capture_s:
            self.pending.append(self._capture(now))
            self.next_capture_s = now + self.period_s
        ready = [frame for frame in self.pending if frame.available_at_s <= now + 1e-9]
        if ready:
            self.latest = ready[-1]
            self.pending = [frame for frame in self.pending if frame.available_at_s > now + 1e-9]
        return self.latest

    def _capture(self, timestamp_s):
        options = mujoco.MjvOption()
        options.geomgroup[:] = [0, 0, 1, 1, 1, 0]
        options.sitegroup[:] = 0
        self.renderer.update_scene(self.data, camera=self.settings["camera_name"], scene_option=options)
        depth = np.asarray(self.renderer.render(), dtype=np.float32).copy()
        valid = (np.isfinite(depth) & (depth >= float(self.settings["min_depth_m"])) &
                 (depth <= float(self.settings["max_depth_m"])))
        if self.rng.random() < float(self.settings["frame_dropout_probability"]):
            valid[:] = False
            status = "frame_dropout"
        else:
            status = "ok"
            sigma = float(self.settings["noise_std_m"])
            if sigma:
                depth[valid] += self.rng.normal(0.0, sigma, int(valid.sum())).astype(np.float32)
            quantum = float(self.settings["quantization_m"])
            if quantum:
                depth[valid] = np.round(depth[valid] / quantum) * quantum
            holes = self.rng.random(depth.shape) < float(self.settings["hole_probability"])
            valid &= ~holes
        valid &= np.isfinite(depth)
        valid &= (depth >= float(self.settings["min_depth_m"])) & (depth <= float(self.settings["max_depth_m"]))
        depth[~valid] = np.nan
        if not valid.any() and status == "ok":
            status = "no_valid_pixels"
        return DepthObservation(
            depth_m=depth, valid_mask=valid, timestamp_s=timestamp_s,
            available_at_s=timestamp_s + self.latency_s,
            frame_id=self.settings["frame_id"], valid=bool(valid.any()), status=status,
            unit="m", min_depth_m=self.settings["min_depth_m"],
            max_depth_m=self.settings["max_depth_m"], intrinsics=self.intrinsics,
            T_body_optical=self.T_body_optical,
            extrinsics_version=self.settings["extrinsics_version"],
            calibration_status=self.settings["calibration_status"],
            metadata={"schema_version": int(self.settings.get("schema_version", 1)),
                      "sensor_model": self.settings["sensor_model"],
                      "noise_model_status": self.settings["noise_model_status"],
                      "noise_std_m": float(self.settings["noise_std_m"]),
                      "quantization_m": float(self.settings["quantization_m"]),
                      "hole_probability": float(self.settings["hole_probability"]),
                      "frame_dropout_probability": float(self.settings["frame_dropout_probability"]),
                      "latency_s": self.latency_s})

    def close(self):
        if self.renderer is not None:
            self.renderer.close()
            self.renderer = None
