"""Versioned metric depth-frame contract shared by simulation and replay."""

import math

import numpy as np


class DepthObservation(object):
    """A depth image in metres with explicit frame, timing and calibration."""

    __slots__ = ("depth_m", "valid_mask", "timestamp_s", "available_at_s", "frame_id",
                 "valid", "status", "unit", "min_depth_m", "max_depth_m", "intrinsics",
                 "T_body_optical", "extrinsics_version", "calibration_status", "metadata")

    def __init__(self, depth_m, valid_mask, timestamp_s, available_at_s, frame_id,
                 valid=True, status="ok", unit="m", min_depth_m=0.15, max_depth_m=6.0,
                 intrinsics=None, T_body_optical=None, extrinsics_version=None,
                 calibration_status="unknown", metadata=None):
        depth = np.asarray(depth_m, dtype=np.float32)
        mask = np.asarray(valid_mask, dtype=bool)
        if depth.ndim != 2 or mask.shape != depth.shape:
            raise ValueError("Depth image and validity mask must be equally shaped 2D arrays")
        timestamp_s, available_at_s = float(timestamp_s), float(available_at_s)
        min_depth_m, max_depth_m = float(min_depth_m), float(max_depth_m)
        if not math.isfinite(timestamp_s) or not math.isfinite(available_at_s):
            raise ValueError("Depth timestamps must be finite")
        if available_at_s < timestamp_s:
            raise ValueError("Depth frame cannot be available before capture")
        if not math.isfinite(min_depth_m) or not math.isfinite(max_depth_m) or min_depth_m <= 0 or max_depth_m <= min_depth_m:
            raise ValueError("Depth range must be finite, positive and increasing")
        if unit != "m":
            raise ValueError("DepthObservation uses metres")
        if np.any(mask & ~np.isfinite(depth)):
            raise ValueError("A nonfinite sample cannot be marked valid")
        if mask.any() and (np.any(depth[mask] < min_depth_m) or np.any(depth[mask] > max_depth_m)):
            raise ValueError("Valid depth samples must be inside configured range")
        if intrinsics is not None:
            intrinsics = np.asarray(intrinsics, dtype=np.float64)
            if intrinsics.shape != (3, 3) or not np.isfinite(intrinsics).all():
                raise ValueError("Camera intrinsics must be a finite 3x3 matrix")
        if T_body_optical is not None:
            T_body_optical = np.asarray(T_body_optical, dtype=np.float64)
            if T_body_optical.shape != (4, 4) or not np.isfinite(T_body_optical).all():
                raise ValueError("T_body_optical must be a finite 4x4 matrix")
        self.depth_m = depth.copy()
        self.valid_mask = mask.copy()
        self.timestamp_s = timestamp_s
        self.available_at_s = available_at_s
        self.frame_id = str(frame_id)
        if not self.frame_id:
            raise ValueError("Depth frame_id must not be empty")
        self.valid = bool(valid) and bool(mask.any())
        self.status = str(status if self.valid else (status if status != "ok" else "no_valid_pixels"))
        self.unit = "m"
        self.min_depth_m, self.max_depth_m = min_depth_m, max_depth_m
        self.intrinsics = None if intrinsics is None else intrinsics.copy()
        self.T_body_optical = None if T_body_optical is None else T_body_optical.copy()
        self.extrinsics_version = None if extrinsics_version is None else str(extrinsics_version)
        self.calibration_status = str(calibration_status)
        self.metadata = dict(metadata or {})

    @property
    def shape(self):
        return self.depth_m.shape

    @property
    def valid_fraction(self):
        return float(self.valid_mask.mean())

    def age_s(self, now_s):
        return max(0.0, float(now_s) - self.timestamp_s)
