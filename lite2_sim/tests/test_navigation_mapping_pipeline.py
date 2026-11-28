"""Offline contracts for the ROS1 mapping launch and its autostart wrapper."""

import re
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest

ROOT = Path(__file__).resolve().parents[2]
LAUNCH_PATH = ROOT / "lite2_sim/hardware/navigation_mapping.launch"
RUN_NAV_STACK = ROOT / "deploy/lite2_autostart/run_nav_stack.sh"

PIPELINE_ARGS = (
    ("self_filter_shared_manager", "LITE2_SELF_FILTER_SHARED_MANAGER", "true"),
    ("decimate_slam_cloud", "LITE2_DECIMATE_SLAM_CLOUD", "true"),
    ("use_shared_filtered_cloud", "LITE2_USE_SHARED_FILTERED_CLOUD", "false"),
    ("odom_downsample_method", "LITE2_ODOM_DOWNSAMPLE_METHOD", "NONE"),
    ("odom_reg_threads", "LITE2_ODOM_REG_THREADS", "3"),
    ("graph_reg_threads", "LITE2_GRAPH_REG_THREADS", "3"),
    ("enable_keyframe_rebuild", "LITE2_KEYFRAME_REBUILD", "false"),
)


@pytest.fixture(scope="module")
def launch() -> ET.Element:
    return ET.parse(LAUNCH_PATH).getroot()


def test_launch_names_are_unique_and_manager_precedes_cropboxes(launch):
    assert launch.tag == "launch"
    nodes = list(launch.iter("node"))
    names = [node.attrib["name"] for node in nodes]
    assert len(names) == len(set(names))

    for parent in [launch, *nodes]:
        params = [param.attrib["name"] for param in parent.findall("param")]
        assert len(params) == len(set(params)), parent.attrib.get("name", launch.tag)

    manager = launch.find("node[@name='$(arg nodelet_manager)']")
    assert manager is not None
    assert manager.get("pkg") == manager.get("type") == "nodelet"
    assert manager.get("args") == "manager"
    manager_index = names.index("$(arg nodelet_manager)")
    assert manager_index < names.index("self_filter_crop_box")
    assert manager_index < names.index("self_filter_harness_crop_box")


@pytest.mark.parametrize(
    ("name", "input_topic", "output_topic"),
    [
        ("self_filter_crop_box", "/rslidar_points", "/rslidar_points_body_filtered"),
        ("self_filter_harness_crop_box", "/rslidar_points_body_filtered", "/rslidar_points_self_filtered"),
    ],
)
def test_cropbox_shared_manager_and_standalone_fallback(launch, name, input_topic, output_topic):
    node = launch.find(f"node[@name='{name}']")
    assert node is not None
    assert node.get("pkg") == node.get("type") == "nodelet"
    assert node.get("if") == "$(arg enable_self_filter)"
    assert node.get("args") == (
        "$(eval 'load pcl/CropBox ' + arg('nodelet_manager') "
        "if arg('self_filter_shared_manager') else 'standalone pcl/CropBox')"
    )
    assert {remap.get("from"): remap.get("to") for remap in node.findall("remap")} == {
        "~input": input_topic,
        "~output": output_topic,
    }


def test_imu_ekf_preserves_standalone_tf_remap(launch):
    odom = launch.find("node[@name='scan_matching_odometry_nodelet']")
    assert odom is not None
    assert odom.get("args") == (
        "$(eval 'standalone hdl_graph_slam/ScanMatchingOdometryNodelet' if arg('use_imu_ekf') "
        "else 'load hdl_graph_slam/ScanMatchingOdometryNodelet ' + arg('nodelet_manager'))"
    )
    remap = odom.find("remap[@from='/tf']")
    assert remap is not None
    assert remap.attrib == {
        "from": "/tf",
        "to": "/airace/ekf/lidar_tf",
        "if": "$(arg use_imu_ekf)",
    }


def test_prefiltering_can_bypass_the_decimator(launch):
    decimator = launch.find("node[@name='slam_cloud_decimator']")
    assert decimator is not None
    assert (decimator.get("pkg"), decimator.get("type")) == ("topic_tools", "drop")
    assert decimator.get("args") == "$(arg points_topic) 1 2 /airace/slam_points"
    assert decimator.get("if") == "$(arg decimate_slam_cloud)"

    prefilter = launch.find("node[@name='prefiltering_nodelet']")
    assert prefilter is not None
    assert prefilter.get("args") == "load hdl_graph_slam/PrefilteringNodelet $(arg nodelet_manager)"
    remap = prefilter.find("remap[@from='/velodyne_points']")
    assert remap is not None
    assert remap.get("to") == (
        "$(eval '/airace/slam_points' if arg('decimate_slam_cloud') else arg('points_topic'))"
    )

    octomap_input = launch.find("node[@name='octomap_server']/remap[@from='cloud_in']")
    assert octomap_input is not None
    assert octomap_input.get("to") == "/filtered_points"


def test_slam_consumers_share_cloud_selection_and_bind_registration_threads(launch):
    defaults = {arg.attrib["name"]: arg.get("default") for arg in launch.findall("arg")}
    assert defaults["slam_points_topic"] == (
        "$(eval '/filtered_points' if arg('use_shared_filtered_cloud') else arg('points_topic'))"
    )

    odom = launch.find("node[@name='scan_matching_odometry_nodelet']")
    graph = launch.find("node[@name='hdl_graph_slam_nodelet']")
    assert odom is not None
    assert graph is not None
    assert graph.get("args") == "load hdl_graph_slam/HdlGraphSlamNodelet $(arg nodelet_manager)"
    odom_params = {param.attrib["name"]: param.get("value") for param in odom.findall("param")}
    graph_params = {param.attrib["name"]: param.get("value") for param in graph.findall("param")}

    assert odom_params["points_topic"] == graph_params["points_topic"] == "$(arg slam_points_topic)"
    assert odom_params["downsample_method"] == "$(arg odom_downsample_method)"
    assert odom_params["downsample_resolution"] == "0.1"
    assert '<param name="downsample_resolution" value="0.1" />' in LAUNCH_PATH.read_text(encoding="utf-8")
    assert odom_params["reg_num_threads"] == "$(arg odom_reg_threads)"
    assert graph_params["reg_num_threads"] == "$(arg graph_reg_threads)"


def test_autostart_forwards_pipeline_args_with_launch_defaults(launch):
    raw = RUN_NAV_STACK.read_bytes()
    assert b"\r" not in raw
    script = raw.decode("utf-8")
    array = re.search(r"^mapping_args=\(\n(.*?)^\)$", script, flags=re.MULTILINE | re.DOTALL)
    assert array is not None
    entries = [line.strip() for line in array.group(1).splitlines()]

    for arg_name, env_name, default in PIPELINE_ARGS:
        arg = launch.find(f"arg[@name='{arg_name}']")
        assert arg is not None
        assert arg.get("default") == default
        assert entries.count(f'"{arg_name}:=${{{env_name}:-{default}}}"') == 1

    commands = re.findall(r'^\s*(roslaunch (?:--wait )?"\$launch".*)$', script, flags=re.MULTILINE)
    assert commands == [
        'roslaunch --wait "$launch" "${mapping_args[@]}" &',
        'roslaunch "$launch" "${mapping_args[@]}" &',
    ]


def test_build_mapping_replay_fast_pipeline_profile(tmp_path):
    from host_ui.tools.build_mapping_replay import build

    out = tmp_path / "fast_pipeline.launch"
    report = build(LAUNCH_PATH, out, "fast_pipeline")
    assert report["profile"] == "fast_pipeline"
    root = ET.parse(out).getroot()
    defaults = {arg.attrib["name"]: arg.get("default") for arg in root.findall("arg")}
    assert defaults["self_filter_shared_manager"] == "true"
    assert defaults["odom_reg_threads"] == "2"
    assert defaults["graph_reg_threads"] == "2"
    assert defaults["odom_downsample_method"] == "VOXELGRID"


OCTOMAP_SRC = (ROOT / "ros1_ws/src/vendor/Lite3_SLAM/octomap_mapping"
               / "octomap_server/src/OctomapServer.cpp")
GROUND_BAND_HEADER = (ROOT / "ros1_ws/src/vendor/Lite3_SLAM/octomap_mapping"
                      / "octomap_server/include/octomap_server/ground_band.hpp")


def test_ground_profile_is_default_and_band_widens_with_range(launch):
    """Far floor rings must stay ground.

    The height error that survives a per-scan floor fit grows with the distance
    the beam travels while the body pitches, so the band must widen with range:
    at 9 m a 2.5 degree excursion puts floor returns about 0.4 m off the plane.
    """
    defaults = {arg.attrib["name"]: arg.get("default") for arg in launch.findall("arg")}
    assert defaults["occupancy_profile"] == "indoor_ground"

    octomap = launch.find("node[@name='octomap_server']")
    params = {param.attrib["name"]: param.get("value") for param in octomap.findall("param")}
    assert params["indoor_ground_rays"] == "$(eval arg('occupancy_profile') == 'indoor_ground')"
    base = float(params["ground_tolerance_m"])
    slope = float(params["ground_tolerance_slope_per_m"])
    assert base <= 0.10  # low obstacles close to the robot must still block
    assert base + slope * 9.0 >= 0.40  # far sweep-lifted floor stays ground
    below = float(params["below_ground_tolerance_m"])
    below_slope = float(params["below_tolerance_slope_per_m"])
    assert below <= 0.20  # drop-offs just below the floor are not written free
    assert below + below_slope * 9.0 >= 0.30  # measured downward residual at 9 m


def test_octomap_ground_split_uses_the_tested_band_header():
    source = OCTOMAP_SRC.read_text(encoding="utf-8")
    assert "#include <octomap_server/ground_band.hpp>" in source
    assert 'm_nh_private.param("ground_tolerance_m"' in source
    assert 'm_nh_private.param("ground_tolerance_slope_per_m"' in source
    assert 'm_nh_private.param("below_ground_tolerance_m"' in source

    split = source.split("void OctomapServer::splitIndoorGround", 1)[1]
    assert "lite2_ground::classify_point" in split
    # The regression: a fixed half-width around the plane let far floor rings
    # through as obstacles, and absolute map-Z windows did the same.
    assert "obstacleBand" not in split
    assert "unsupportedObstacleBand" not in split

    header = GROUND_BAND_HEADER.read_text(encoding="utf-8")
    assert "tolerance_slope_per_m" in header
    test_source = (GROUND_BAND_HEADER.parents[2] / "test/ground_band_test.cpp").read_text(
        encoding="utf-8")
    assert "sweep_wave" in test_source and "far_wall" in test_source


def test_ground_band_cpp_unit_runs_when_a_compiler_is_available(tmp_path):
    """Compile and run the pure geometry test instead of only grepping it.

    Linux CI has g++; Windows host-test runs skip. The package build itself
    never compiles test/, so this is the only gate on ground_band.hpp.
    """
    import shutil
    import subprocess

    compiler = shutil.which("g++") or shutil.which("c++")
    if compiler is None:
        pytest.skip("no C++ compiler on PATH")
    package = GROUND_BAND_HEADER.parents[2]
    binary = tmp_path / "ground_band_test"
    subprocess.run(
        [compiler, "-std=c++11", "-O2", "-I" + str(package / "include"),
         str(package / "test/ground_band_test.cpp"), "-o", str(binary)],
        check=True, capture_output=True, text=True)
    result = subprocess.run([str(binary)], check=True, capture_output=True, text=True)
    assert "GROUND_BAND_TESTS_PASSED" in result.stdout
