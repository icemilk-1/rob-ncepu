"""Gate whether a recorded bag/metadata set is ready for FAST-LIO2 comparison.

Does not install FAST-LIO, start ROS, or claim accuracy gains. A failed gate
means keep optimizing hdl_graph_slam; a passed gate only authorizes a same-bag
offline comparison.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[2]

REQUIRED_CHECKS = (
    "has_raw_lidar_topic",
    "lidar_frame_known",
    "point_timestamps_present",
    "point_timestamp_unit_known",
    "imu_topic_present",
    "imu_rate_hz_ok",
    "imu_gravity_axis_known",
    "extrinsic_lidar_imu_known",
    "time_sync_method_known",
)


def evaluate(metadata: dict[str, Any]) -> dict[str, Any]:
    checks: dict[str, Any] = {}
    topics = set(metadata.get("topics") or [])
    checks["has_raw_lidar_topic"] = bool(
        topics.intersection({"/rslidar_points", "/velodyne_points", "/livox/lidar"}))
    checks["lidar_frame_known"] = bool(metadata.get("lidar_frame"))
    checks["point_timestamps_present"] = bool(metadata.get("point_timestamps_present"))
    checks["point_timestamp_unit_known"] = str(
        metadata.get("point_timestamp_unit") or "") in {"seconds", "nanoseconds", "relative_scan"}
    checks["imu_topic_present"] = bool(
        topics.intersection({"/imu/data", "/imu", "/livox/imu"}))
    rate = metadata.get("imu_rate_hz")
    try:
        rate_f = float(rate)
    except (TypeError, ValueError):
        rate_f = 0.0
    checks["imu_rate_hz_ok"] = rate_f >= 100.0
    checks["imu_gravity_axis_known"] = str(metadata.get("imu_gravity_axis") or "") in {
        "+z", "-z", "+y", "-y", "+x", "-x"}
    extrinsic = metadata.get("extrinsic_lidar_imu") or {}
    checks["extrinsic_lidar_imu_known"] = bool(
        extrinsic.get("source") in {"measured", "cad", "vendor_doc"}
        and extrinsic.get("translation_m") is not None
        and extrinsic.get("rotation") is not None)
    checks["time_sync_method_known"] = str(metadata.get("time_sync_method") or "") in {
        "hardware_sync", "ptp", "host_same_clock", "bag_recorded_same_host"}

    failed = [name for name in REQUIRED_CHECKS if not checks.get(name)]
    kiss_icp_ok = bool(checks["has_raw_lidar_topic"] and checks["lidar_frame_known"])
    return {
        "schema": "lite2-fastlio-input-gate-v1",
        "scope": "input_readiness_only",
        "real_robot_validated": False,
        "checks": checks,
        "failed_checks": failed,
        "fastlio_comparison_authorized": not failed,
        "kiss_icp_baseline_authorized": kiss_icp_ok,
        "production_frontend_unchanged": True,
        "notes": [
            "Passing this gate only authorizes same-bag offline comparison.",
            "Do not replace /projected_map host contract when swapping a frontend.",
            "Loop-closure occupancy rebuild remains required regardless of frontend.",
        ],
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--metadata", type=Path, required=True,
                        help="JSON describing bag topics and sensor metadata")
    parser.add_argument("--out", type=Path,
                        default=ROOT / "docs/acceptance/fastlio_input_gate.json")
    args = parser.parse_args(argv)
    metadata = json.loads(args.metadata.read_text(encoding="utf-8"))
    report = evaluate(metadata)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n",
                        encoding="utf-8")
    print(json.dumps({
        "output": str(args.out.resolve()),
        "fastlio_comparison_authorized": report["fastlio_comparison_authorized"],
        "failed_checks": report["failed_checks"],
    }, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
