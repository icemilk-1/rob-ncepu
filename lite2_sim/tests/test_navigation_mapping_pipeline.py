"""Offline XML contract tests for the zero-copy / CPU-quota mapping launch pipeline."""
from __future__ import annotations

from pathlib import Path
import xml.etree.ElementTree as ET

from host_ui.tools import build_mapping_replay

ROOT = Path(__file__).resolve().parents[2]
LAUNCH_PATH = ROOT / "lite2_sim" / "hardware" / "navigation_mapping.launch"
RUN_NAV_STACK = ROOT / "deploy" / "lite2_autostart" / "run_nav_stack.sh"


def _load_launch() -> ET.Element:
    return ET.fromstring(LAUNCH_PATH.read_bytes())


def _arg_default(root: ET.Element, name: str) -> str:
    el = root.find(f"arg[@name='{name}']")
    assert el is not None, f"missing <arg name='{name}'>"
    return el.get("default", "")


def _node_param(root: ET.Element, node_name: str, param_name: str) -> str:
    node = root.find(f"node[@name='{node_name}']")
    assert node is not None, f"missing <node name='{node_name}'>"
    param = node.find(f"param[@name='{param_name}']")
    assert param is not None, f"missing param {node_name}/{param_name}"
    return param.get("value", "")


def test_navigation_mapping_launch_xml_and_manager_order():
    root = _load_launch()
    assert _arg_default(root, "nodelet_manager") == "velodyne_nodelet_manager"
    node_names = [n.get("name") for n in root.findall("node")]
    assert "$(arg nodelet_manager)" in node_names
    mgr_idx = node_names.index("$(arg nodelet_manager)")
    assert mgr_idx < node_names.index("self_filter_crop_box")
    assert mgr_idx < node_names.index("self_filter_harness_crop_box")


def test_self_filter_cropboxes_use_shared_manager_with_standalone_fallback():
    root = _load_launch()
    assert _arg_default(root, "self_filter_shared_manager") == "true"
    for name in ("self_filter_crop_box", "self_filter_harness_crop_box"):
        node = root.find(f"node[@name='{name}']")
        assert node is not None
        args = node.get("args", "")
        assert "load pcl/CropBox" in args
        assert "standalone pcl/CropBox" in args
        assert "self_filter_shared_manager" in args
        assert node.find("remap[@from='/tf']") is None


def test_imu_ekf_tf_isolation_stays_standalone():
    """ROS1 red line: /tf remap on scan_matching_odometry must stay standalone."""
    root = _load_launch()
    node = root.find("node[@name='scan_matching_odometry_nodelet']")
    assert node is not None
    args = node.get("args", "")
    assert "standalone hdl_graph_slam/ScanMatchingOdometryNodelet" in args
    assert "arg('use_imu_ekf')" in args
    tf_remap = node.find("remap[@from='/tf']")
    assert tf_remap is not None
    assert tf_remap.get("to") == "/airace/ekf/lidar_tf"
    assert tf_remap.get("if") == "$(arg use_imu_ekf)"


def test_cpu_quota_and_shared_cloud_args_bound_to_slam_nodes():
    root = _load_launch()
    assert _arg_default(root, "odom_reg_threads") == "3"
    assert _arg_default(root, "graph_reg_threads") == "3"
    assert _arg_default(root, "use_shared_filtered_cloud") == "false"
    assert _arg_default(root, "odom_downsample_method") == "NONE"
    assert _arg_default(root, "odom_downsample_resolution") == "0.1"
    assert "/filtered_points" in _arg_default(root, "slam_points_topic")

    assert _node_param(root, "scan_matching_odometry_nodelet", "points_topic") == "$(arg slam_points_topic)"
    assert _node_param(root, "scan_matching_odometry_nodelet", "reg_num_threads") == "$(arg odom_reg_threads)"
    assert _node_param(root, "scan_matching_odometry_nodelet", "downsample_method") == "$(arg odom_downsample_method)"
    assert _node_param(root, "scan_matching_odometry_nodelet", "downsample_resolution") == "$(arg odom_downsample_resolution)"

    assert _node_param(root, "hdl_graph_slam_nodelet", "points_topic") == "$(arg slam_points_topic)"
    assert _node_param(root, "hdl_graph_slam_nodelet", "reg_num_threads") == "$(arg graph_reg_threads)"


def test_external_topic_contracts_preserved():
    root = _load_launch()
    decimator = root.find("node[@name='slam_cloud_decimator']")
    assert decimator is not None
    assert "/airace/slam_points" in decimator.get("args", "")
    harness = root.find("node[@name='self_filter_harness_crop_box']")
    assert harness is not None
    out_remap = harness.find("remap[@from='~output']")
    assert out_remap is not None and out_remap.get("to") == "/rslidar_points_self_filtered"
    map_param = root.find("param[@name='/host_ui/map_topic']")
    assert map_param is not None and "/projected_map" in map_param.get("value", "")


def test_run_nav_stack_wires_optional_pipeline_env_vars():
    script = RUN_NAV_STACK.read_text(encoding="utf-8")
    for env_name, arg_name in (
        ("LITE2_SELF_FILTER_SHARED_MANAGER", "self_filter_shared_manager:="),
        ("LITE2_ODOM_REG_THREADS", "odom_reg_threads:="),
        ("LITE2_GRAPH_REG_THREADS", "graph_reg_threads:="),
        ("LITE2_USE_SHARED_FILTERED_CLOUD", "use_shared_filtered_cloud:="),
        ("LITE2_ODOM_DOWNSAMPLE_METHOD", "odom_downsample_method:="),
        ("LITE2_ODOM_DOWNSAMPLE_RESOLUTION", "odom_downsample_resolution:="),
    ):
        assert env_name in script
        assert arg_name in script


def test_build_mapping_replay_fast_pipeline_profile(tmp_path):
    out = tmp_path / "fast_pipeline.launch"
    meta = build_mapping_replay.build(LAUNCH_PATH, out, "fast_pipeline")
    assert meta["profile"] == "fast_pipeline"
    root = ET.fromstring(out.read_bytes())
    assert _arg_default(root, "self_filter_shared_manager") == "true"
    assert _arg_default(root, "odom_reg_threads") == "2"
    assert _arg_default(root, "graph_reg_threads") == "2"
    assert _arg_default(root, "odom_downsample_method") == "VOXELGRID"
    assert _arg_default(root, "odom_downsample_resolution") == "0.15"
