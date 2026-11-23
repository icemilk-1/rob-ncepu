"""Python 2.7 and Python 3 compatible perception configuration loader."""
from __future__ import print_function

import json
import os

try:
    string_types = (basestring,)
except NameError:
    string_types = (str,)


LOCALIZATION_MAX_AGE_S = 0.6


DEFAULTS = {
    "map_topic": "/projected_map",
    "depth_topic": "/camera/aligned_depth_to_color/image_raw",
    "lidar_topic": "/rslidar_points",
    "obstacle_topic": "/airace/obstacles",
    "depth_max_age_s": 0.5,
    "lidar_max_age_s": 0.36,
    "map_correction_max_age_s": 8.0,
    "obstacle_max_age_s": 0.5,
    "expected_depth_encodings": ["16UC1", "32FC1"],
    "expected_depth_frame": None,
}


def _finite_positive(value, default):
    try:
        value = float(value)
    except (TypeError, ValueError):
        return default
    if value != value or value in (float("inf"), float("-inf")) or value <= 0:
        return default
    return value


def _source_root():
    root = os.environ.get("AIRACE_SOURCE_ROOT", "").strip()
    if root:
        return root
    return os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))


def default_path():
    override = os.environ.get("AIRACE_PERCEPTION_CONFIG", "").strip()
    if override:
        return os.path.abspath(os.path.expanduser(override))
    return os.path.join(_source_root(), "lite2_sim", "config", "perception.json")


def normalize(data):
    result = dict(DEFAULTS)
    if isinstance(data, dict):
        result.update(data)
    for key in ("map_topic", "depth_topic", "lidar_topic", "obstacle_topic"):
        value = result.get(key)
        if not isinstance(value, string_types) or not value.strip():
            result[key] = DEFAULTS[key]
        else:
            result[key] = value.strip()
    for key in ("depth_max_age_s", "lidar_max_age_s", "map_correction_max_age_s",
                "obstacle_max_age_s"):
        result[key] = _finite_positive(result.get(key), DEFAULTS[key])
    encodings = result.get("expected_depth_encodings")
    if not isinstance(encodings, list) or not encodings:
        encodings = list(DEFAULTS["expected_depth_encodings"])
    result["expected_depth_encodings"] = [str(item) for item in encodings if str(item).strip()]
    if not result["expected_depth_encodings"]:
        result["expected_depth_encodings"] = list(DEFAULTS["expected_depth_encodings"])
    frame = result.get("expected_depth_frame")
    result["expected_depth_frame"] = frame.strip() if isinstance(frame, string_types) and frame.strip() else None
    return result


def load(path=None):
    filename = os.path.abspath(os.path.expanduser(path or default_path()))
    data = {}
    try:
        with open(filename, "r") as handle:
            loaded = json.load(handle)
            if isinstance(loaded, dict):
                data = loaded
    except (IOError, OSError, ValueError):
        data = {}
    return normalize(data)
