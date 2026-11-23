"""Unit tests for mapping-consistency offline tools (no ROS / no robot)."""
import importlib.util
import json
import math
from pathlib import Path

import pytest

from host_ui.app.map_identity import attach_identity, is_significant_correction
from host_ui.app.types import GridMap
from host_ui.tools.build_mapping_bag_manifest import build_manifest
from host_ui.tools.build_mapping_replay import SOURCE, build
from host_ui.tools.compare_mapping_replay import compare_reports, summarize_poses
from host_ui.tools.fastlio_input_gate import evaluate

ROOT = Path(__file__).resolve().parents[2]


def _load(relative: str):
    import sys

    path = ROOT / relative
    name = f"mapping_consistency_{path.stem}"
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


def test_bag_manifest_lists_five_scenarios_without_claiming_bags():
    report = build_manifest()
    assert report["bags_present"] is False
    assert len(report["scenarios"]) == 5
    assert "/rslidar_points" in report["required_topics"]
    assert "/projected_map" in report["isolation"]["never_replay_topics"]


def test_ground_replay_profile_remaps_octomap_only(tmp_path):
    original = SOURCE.read_bytes()
    target = tmp_path / "ground.launch"
    report = build(SOURCE, target, "ground")
    assert SOURCE.read_bytes() == original
    text = target.read_text(encoding="utf-8")
    assert 'from="cloud_in" to="/obstacle_points"' in text
    assert 'name="pointcloud_min_z" value="-2.0"' in text
    assert report["production_unchanged"] is True
    assert report["external_nodes"][0]["name"] == "obstacle_cloud_filter"
    assert len(report["changes"]) == 4


def test_compare_blocks_promotion_without_same_bag_and_operator():
    baseline = {"bag_id": "a", "scenario": "yaw_90", "wall_ghost_m": 0.30,
                "endpoint_error_m": 0.40}
    turns = {"bag_id": "a", "scenario": "yaw_90", "wall_ghost_m": 0.10,
             "endpoint_error_m": 0.20, "processing_lag_p95_s": 0.05,
             "queue_backlog_frames": 0}
    report = compare_reports(baseline, turns)
    assert report["production_launch_modified"] is False
    assert report["promotion"]["recommend_update_production"] is False
    assert "operator_confirmation_required" in report["promotion"]["blockers"]
    turns["operator_confirms_better"] = True
    promoted = compare_reports(baseline, turns)
    assert promoted["promotion"]["recommend_update_production"] is True


def test_summarize_poses_ranges():
    poses = [{"x": 0.0, "y": 0.0, "yaw_deg": 0.0},
             {"x": 0.04, "y": -0.01, "yaw_deg": 1.5}]
    summary = summarize_poses(poses)
    assert summary["count"] == 2
    assert abs(summary["xy_range_m"] - 0.04) < 1e-9


def test_ground_relative_split_keeps_desk_leg_drops_floor_and_body():
    module = _load("lite2_sim/hardware/ground_relative_filter.py")
    points = [
        (0.0, 0.0, 0.0),      # floor / body-ish
        (-0.2, 0.0, 0.05),    # inside default body box
        (1.0, 0.0, 0.08),     # low obstacle
        (2.0, 0.0, 1.2),      # wall-ish
        (3.0, 0.0, 2.5),      # too high for obstacle band
    ]
    result = module.split_clouds(points, floor_z=0.0, apply_body_crop=True)
    obstacles = set(result["obstacle_points"])
    assert (1.0, 0.0, 0.08) in obstacles
    assert (2.0, 0.0, 1.2) in obstacles
    assert (0.0, 0.0, 0.0) not in obstacles
    assert (-0.2, 0.0, 0.05) not in obstacles
    assert result["rejected"]["body_crop"] >= 1
    assert result["real_robot_validated"] is False


def test_keyframe_rebuild_moves_wall_after_pose_update():
    module = _load("lite2_sim/hardware/keyframe_occupancy_rebuild.py")
    builder = module.KeyframeMapBuilder(resolution=0.05, max_range=5.0)
    builder.upsert(module.Keyframe(
        keyframe_id=1, stamp=1.0, cloud_frame="base_link",
        sensor_origin=(0.0, 0.0, 0.0),
        cloud=[(1.0, 0.0, 0.2)],
        optimized_pose=(0.0, 0.0, 0.0), revision=1,
    ))
    first = builder.rebuild()
    gx0, gy0 = first.index(1.0, 0.0)
    assert first.get_cell(gx0, gy0) == 2
    builder.update_pose(1, (0.0, 0.0, math.radians(90.0)), revision=2)
    second = builder.rebuild()
    assert second.content_revision == 2
    assert second.map_identity.startswith("kf-rebuild-2-")
    # After +90 deg yaw, the same body-frame point lies near (0, 1).
    gx1, gy1 = second.index(0.0, 1.0)
    assert second.get_cell(gx1, gy1) == 2
    exported = builder.export_keyframes()
    restored = module.KeyframeMapBuilder.from_export(exported, resolution=0.05)
    assert len(restored.export_keyframes()) == 1


def test_map_identity_correction_requires_explicit_revision():
    previous = GridMap(10, 10, 0.05, origin=(0.0, 0.0, 0.0))
    current = GridMap(12, 12, 0.05, origin=(0.2, 0.0, 0.0))
    assert is_significant_correction(previous, current) is False
    attach_identity(current, content_revision=3, map_identity="kf-rebuild-3-deadbeef")
    attach_identity(previous, content_revision=2, map_identity="kf-rebuild-2-cafebabe")
    assert is_significant_correction(previous, current) is True


def test_fastlio_gate_fails_without_imu_metadata():
    report = evaluate({
        "topics": ["/rslidar_points"],
        "lidar_frame": "rslidar",
        "point_timestamps_present": False,
    })
    assert report["fastlio_comparison_authorized"] is False
    assert report["kiss_icp_baseline_authorized"] is True
    assert "imu_topic_present" in report["failed_checks"]
    assert report["production_frontend_unchanged"] is True


def test_fastlio_gate_passes_complete_metadata():
    report = evaluate({
        "topics": ["/rslidar_points", "/imu/data"],
        "lidar_frame": "rslidar",
        "point_timestamps_present": True,
        "point_timestamp_unit": "seconds",
        "imu_rate_hz": 200,
        "imu_gravity_axis": "+z",
        "extrinsic_lidar_imu": {
            "source": "measured",
            "translation_m": [0.0, 0.0, 0.05],
            "rotation": [0, 0, 0, 1],
        },
        "time_sync_method": "bag_recorded_same_host",
    })
    assert report["failed_checks"] == []
    assert report["fastlio_comparison_authorized"] is True


def test_indoor_candidates_keep_the_same_cloud_and_map_contract(tmp_path):
    from xml.etree import ElementTree
    from host_ui.tools.build_mapping_replay import SOURCE, build

    for profile in ("baseline", "ray_origin", "indoor_ground", "navigation_height"):
        output = tmp_path / (profile + ".launch")
        build(SOURCE, output, profile)
        root = ElementTree.parse(output).getroot()
        assert root.find("arg[@name='occupancy_profile']").get("default") == profile
        octomap = root.find("node[@name='octomap_server']")
        assert octomap.find("remap[@from='cloud_in']").get("to") == "/filtered_points"
        assert octomap.find("param[@name='sensor_origin_frame']") is not None
        assert octomap.find("param[@name='indoor_ground_rays']") is not None
        assert root.find("param[@name='/use_sim_time']").get("value") == "true"
