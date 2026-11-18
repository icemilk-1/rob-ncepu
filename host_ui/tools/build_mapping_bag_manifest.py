"""Build an offline rosbag recording manifest for mapping A/B work.

Does not start ROS, contact a robot, or claim bags already exist. Emits the
five scenarios required by the mapping-consistency plan and the topic allowlist
for isolated replay.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]

REQUIRED_TOPICS = (
    "/rslidar_points",
    "/tf",
    "/tf_static",
)
RECOMMENDED_TOPICS = (
    "/imu/data",
    "/imu",
    "/livox/imu",
    "/filtered_points",
    "/hdl_graph_slam/odom",
    "/scan_matching_odometry/transform",
    "/airace/state",
)
NEVER_REPLAY = (
    "/odom",
    "/projected_map",
    "/map",
    "/filtered_points",  # when raw cloud exists; avoid double-prefilter
)

SCENARIOS = (
    {
        "id": "stationary_stand_60s",
        "title": "静止站立 60 s",
        "duration_s": 60,
        "motion": "none",
        "metrics": ["odom_xy_range_m", "map_xy_range_m", "yaw_range_deg"],
        "pass_targets": {"xy_range_m": 0.05, "yaw_range_deg": 2.0},
    },
    {
        "id": "measured_line",
        "title": "量测直线往返",
        "duration_s": None,
        "motion": "measured_translation",
        "metrics": ["distance_error_m", "distance_error_ratio"],
        "pass_targets": {"distance_error_m_or_5pct": True},
    },
    {
        "id": "yaw_90_left_right",
        "title": "左右各转 90°",
        "duration_s": None,
        "motion": "in_place_yaw",
        "metrics": ["yaw_direction_ok", "endpoint_error_m", "wall_ghost_m"],
        "pass_targets": {"wall_ghost_m": 0.15},
    },
    {
        "id": "rectangle_loop",
        "title": "矩形闭环回起点",
        "duration_s": None,
        "motion": "rectangle_loop",
        "metrics": ["endpoint_error_m", "wall_ghost_m", "loop_events"],
        "pass_targets": {"wall_ghost_m": 0.15},
    },
    {
        "id": "low_obstacles",
        "title": "低矮障碍 5/10 cm 与桌腿",
        "duration_s": None,
        "motion": "slow_pass",
        "metrics": ["false_floor_hits", "missed_low_obstacles", "body_ghost_hits"],
        "pass_targets": {"observed_with_sensor_evidence": True},
    },
)


def build_manifest() -> dict:
    record_topics = list(REQUIRED_TOPICS) + [
        topic for topic in RECOMMENDED_TOPICS if topic not in REQUIRED_TOPICS]
    return {
        "schema": "lite2-mapping-bag-manifest-v1",
        "scope": "recording_checklist_only",
        "real_robot_validated": False,
        "bags_present": False,
        "isolation": {
            "use_separate_ros_master": True,
            "never_replay_alongside_live_robot": True,
            "never_replay_topics": list(NEVER_REPLAY),
            "play": "rosbag play --clock <bag>",
        },
        "required_topics": list(REQUIRED_TOPICS),
        "recommended_topics": list(RECOMMENDED_TOPICS),
        "record_command_template": (
            "rosbag record -O mapping_<scenario>.bag " + " ".join(record_topics)
        ),
        "scenarios": list(SCENARIOS),
        "notes": [
            "Bag must contain raw /rslidar_points; do not rely on /filtered_points alone.",
            "Replay baseline.launch and turns.launch separately after clearing maps/processes.",
            "Production navigation_mapping.launch stays unchanged until turns A/B evidence.",
        ],
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--out",
        type=Path,
        default=ROOT / "research/mapping_replay/bag_manifest.json",
    )
    args = parser.parse_args(argv)
    report = build_manifest()
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n",
                        encoding="utf-8")
    print(json.dumps({"output": str(args.out.resolve()),
                      "scenarios": len(report["scenarios"]),
                      "bags_present": False}, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
