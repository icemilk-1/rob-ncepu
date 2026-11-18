"""Offline replay of a saved versioned LiDAR+Depth observation."""

import argparse
import hashlib
import json
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "lite2_sim"))
sys.path.insert(0, str(ROOT / "lite2_sim/controllers/sensor_capture"))
from navigation_core.multimodal import MultimodalNavigationEncoder, load_observation


def replay(input_path, output_path):
    observation = load_observation(input_path)
    encoder = MultimodalNavigationEncoder()
    features = encoder.encode(observation)
    output_path = Path(output_path)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    npy_path = output_path if output_path.suffix.lower() == ".npy" else output_path.with_suffix(".npy")
    np.save(npy_path, features, allow_pickle=False)
    digest = hashlib.sha256(npy_path.read_bytes()).hexdigest()
    result = {"input": str(Path(input_path).resolve()),
              "input_schema_version": observation.schema_version,
              "encoder_version": encoder.version,
              "feature_dimension": int(features.shape[0]),
              "depth_timestamp_s": observation.depth.timestamp_s,
              "depth_valid_fraction": observation.depth.valid_fraction,
              "output": str(npy_path.resolve()),
              "output_sha256": digest, "replayed": True}
    output_path.with_suffix(".json").write_text(json.dumps(result, indent=2), encoding="utf-8")
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    print(json.dumps(replay(args.input, args.output), indent=2))


if __name__ == "__main__":
    main()
