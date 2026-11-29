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
    ("odom_downsample_method", "LITE2_ODOM_DOWNSAMPLE_METHOD", "VOXELGRID"),
    ("odom_reg_threads", "LITE2_ODOM_REG_THREADS", "2"),
    ("graph_reg_threads", "LITE2_GRAPH_REG_THREADS", "2"),
    ("enable_keyframe_rebuild", "LITE2_KEYFRAME_REBUILD", "false"),
    ("projected_speckle_max_cells", "LITE2_PROJECTED_SPECKLE_MAX_CELLS", "0"),
    ("max_ramp_slope", "LITE2_MAX_RAMP_SLOPE", "0.50"),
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
PROJECTED_SPECKLE_HEADER = (
    ROOT / "ros1_ws/src/vendor/Lite3_SLAM/octomap_mapping"
    / "octomap_server/include/octomap_server/projected_speckle.hpp")


def test_live_octomap_latches_projection_but_builds_3d_products_on_demand(launch):
    node = launch.find("node[@name='octomap_server']")
    assert node.find("param[@name='latch']").get("value") == "true"
    assert node.find("param[@name='latch_3d_topics']").get("value") == "false"
    source = OCTOMAP_SRC.read_text(encoding="utf-8")
    assert '"projected_map", 5, m_latchedTopics' in source
    for topic, publisher in (
        ("occupied_cells_vis_array", "m_markerPub"),
        ("free_cells_vis_array", "m_fmarkerPub"),
        ("octomap_point_cloud_centers", "m_pointCloudPub"),
        ("octomap_binary", "m_binaryMapPub"),
        ("octomap_full", "m_fullMapPub"),
    ):
        assert f'"{topic}", 1, m_latched3DTopics' in source
        assert f"m_latched3DTopics || {publisher}.getNumSubscribers() > 0" in source
    assert "m_publish2DMap(false)" in source
    publish_all = source.split("void OctomapServer::publishAll", 1)[1]
    assert publish_all.index("m_publish2DMap =") < publish_all.index("handlePreNodeTraversal(rostime)")
    assert "begin_leafs_bbx(bbxMin, bbxMax, m_maxTreeDepth)" in publish_all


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
    local = launch.find("node[@name='local_terrain_classifier']")
    assert local.get("respawn") == "true" and local.get("required") is None
    crop = launch.find("node[@name='terrain_range_crop']")
    # The harness CropBox publishes every cloud twice (same header.stamp), so the
    # terrain path decimates once before the crop; SLAM is covered separately by
    # slam_cloud_decimator. Keep the dedup on the same source as the crop.
    dedup = launch.find("node[@name='terrain_cloud_dedup']")
    assert dedup is not None
    assert dedup.get("args") == "$(arg points_topic) 1 2 /airace/local_terrain_cloud"
    assert crop.find("remap[@from='~input']").get("to") == "/airace/local_terrain_cloud"
    assert local.find("remap[@from='cloud_in']").get("to") == crop.find("remap[@from='~output']").get("to")
    for name in ("ground_tolerance_m", "ground_tolerance_slope_per_m",
                 "below_ground_tolerance_m", "below_tolerance_slope_per_m",
                 "max_ramp_slope"):
        assert local.find(f"param[@name='{name}']").get("value") == params[name] == f"$(arg {name})"
    assert float(defaults["max_ramp_slope"]) == pytest.approx(0.50)
    base = float(defaults["ground_tolerance_m"])
    slope = float(defaults["ground_tolerance_slope_per_m"])
    assert base <= 0.10  # low obstacles close to the robot must still block
    assert base + slope * 9.0 >= 0.40  # far sweep-lifted floor stays ground
    below = float(defaults["below_ground_tolerance_m"])
    below_slope = float(defaults["below_tolerance_slope_per_m"])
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


def test_projected_speckle_filter_is_wired_and_preserves_thin_obstacles_by_default(launch):
    """Tiny occupied clusters must not close a physically empty gap.

    /projected_map is a column projection, so a stray return becomes an occupied
    cell that the planner inflates by nav.inflate_m. The filter publishes
    connected occupied components of at most N cells as free; the default must
    stay small because real chair legs also project as small clusters.
    """
    octomap = launch.find("node[@name='octomap_server']")
    params = {param.attrib["name"]: param.get("value") for param in octomap.findall("param")}
    assert params["projected_speckle_max_cells"] == "$(arg projected_speckle_max_cells)"
    defaults = {arg.attrib["name"]: arg.get("default") for arg in launch.findall("arg")}
    limit = int(defaults["projected_speckle_max_cells"])
    assert limit == 0

    source = OCTOMAP_SRC.read_text(encoding="utf-8")
    assert "#include <octomap_server/projected_speckle.hpp>" in source
    assert 'm_nh_private.param("projected_speckle_max_cells"' in source
    publish = source.split("void OctomapServer::publishProjected2DMap", 1)[1]
    assert "removeSmallOccupiedComponents" in publish
    # Filter a copy: the internal grid must keep every leaf so a component that
    # grows past the limit reappears on the next publish.
    assert "nav_msgs::OccupancyGrid filtered(m_gridmap);" in publish


def test_projected_speckle_cpp_unit_runs_when_a_compiler_is_available(tmp_path):
    import shutil
    import subprocess

    compiler = shutil.which("g++") or shutil.which("c++")
    if compiler is None:
        pytest.skip("no C++ compiler on PATH")
    package = PROJECTED_SPECKLE_HEADER.parents[2]
    binary = tmp_path / "projected_speckle_test"
    subprocess.run(
        [compiler, "-std=c++11", "-O2", "-I" + str(package / "include"),
         str(package / "test/projected_speckle_test.cpp"), "-o", str(binary)],
        check=True, capture_output=True, text=True)
    result = subprocess.run([str(binary)], check=True, capture_output=True, text=True)
    assert "PROJECTED_SPECKLE_TESTS_PASSED" in result.stdout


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


def test_ramp_profile_is_wired_and_cpp_unit_runs(tmp_path):
    import shutil
    import subprocess

    source = OCTOMAP_SRC.read_text(encoding="utf-8")
    assert "#include <octomap_server/ramp_profile.hpp>" in source
    assert 'm_nh_private.param("max_ramp_slope"' in source
    split = source.split("void OctomapServer::splitIndoorGround", 1)[1]
    assert "lite2_ramp::fit_radial_ramps" in split
    assert "lite2_ramp::filter_ramp_cells" in split

    compiler = shutil.which("g++") or shutil.which("c++")
    if compiler is None:
        pytest.skip("no C++ compiler on PATH")
    package = GROUND_BAND_HEADER.parents[2]
    binary = tmp_path / "ramp_profile_test"
    subprocess.run(
        [compiler, "-std=c++11", "-O2", "-I" + str(package / "include"),
         str(package / "test/ramp_profile_test.cpp"), "-o", str(binary)],
        check=True, capture_output=True, text=True)
    result = subprocess.run([str(binary)], check=True, capture_output=True, text=True)
    assert "RAMP_PROFILE_TESTS_PASSED" in result.stdout
