"""Load stock Nav2 Humble navigation in an isolated ROS namespace."""
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, GroupAction, IncludeLaunchDescription, OpaqueFunction,
    RegisterEventHandler, SetEnvironmentVariable,
)
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import PushRosNamespace

CONFIG_DIR = Path(__file__).resolve().parent


class ParameterDumper(yaml.SafeDumper):
    def ignore_aliases(self, data):
        return True


def merge(base, override):
    for key, value in override.items():
        if isinstance(value, dict) and isinstance(base.get(key), dict):
            merge(base[key], value)
        else:
            base[key] = value


def launch_nav2(context):
    namespace = LaunchConfiguration("namespace").perform(context).strip("/")
    if not namespace or "/" in namespace:
        raise ValueError("A single nonempty shadow namespace is required")
    bringup = Path(get_package_share_directory("nav2_bringup"))
    nav2_bt = Path(get_package_share_directory("nav2_bt_navigator"))
    with (bringup / "params" / "nav2_params.yaml").open() as source:
        parameters = yaml.safe_load(source)
    with (CONFIG_DIR / "shadow_params.yaml").open() as source:
        override = yaml.safe_load(source)
    # Remove DWB and the example costmap observation source before overlaying.
    del parameters["controller_server"]["ros__parameters"]["FollowPath"]
    for key in ("local_costmap", "global_costmap"):
        stock = parameters[key][key]["ros__parameters"]
        for layer in ("obstacle_layer", "voxel_layer"):
            stock.pop(layer, None)
        stock.pop("robot_radius", None)
    merge(parameters, override)
    explore = LaunchConfiguration("explore").perform(context).lower() == "true"
    for key in ("local_costmap", "global_costmap"):
        costmap = parameters[key][key]["ros__parameters"]
        costmap["static_layer"]["map_topic"] = f"/{namespace}/map"
        lidar = costmap["obstacle_layer"]["lidar"]
        lidar["topic"] = f"/{namespace}/scan" if explore else f"/{namespace}/rslidar_points"
        if explore:
            lidar["data_type"] = "LaserScan"
            lidar["inf_is_valid"] = False
    bt = parameters["bt_navigator"]["ros__parameters"]
    bt["default_nav_to_pose_bt_xml"] = str(
        nav2_bt / "behavior_trees" / "navigate_to_pose_w_replanning_and_recovery.xml")

    temporary = TemporaryDirectory(prefix="airace-nav2-")
    target = Path(temporary.name) / "nav2.yaml"
    target.write_text(yaml.dump(parameters, Dumper=ParameterDumper), encoding="utf-8")
    cleanup = RegisterEventHandler(OnShutdown(
        on_shutdown=lambda _event, _context: temporary.cleanup()))
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(bringup / "launch" / "navigation_launch.py")),
        launch_arguments={
            "namespace": namespace,
            "params_file": str(target),
            "use_sim_time": LaunchConfiguration("use_sim_time"),
            "use_composition": "False",
            "autostart": "True",
        }.items(),
    )
    actions = [cleanup, GroupAction([PushRosNamespace(namespace), navigation])]
    if explore:
        for script in ("cloud_to_scan.py", "frontier_explorer.py"):
            actions.append(ExecuteProcess(cmd=[
                sys.executable, "-B", str(CONFIG_DIR / script), "--ros-args",
                "-r", f"__ns:=/{namespace}", "-r", f"/tf:=/{namespace}/tf",
                "-r", f"/tf_static:=/{namespace}/tf_static", "-p",
                ["use_sim_time:=", LaunchConfiguration("use_sim_time")],
            ], output="screen"))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("namespace", default_value="airace_nav2"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("explore", default_value="false"),
        SetEnvironmentVariable("ROS_LOCALHOST_ONLY", "1"),
        OpaqueFunction(function=launch_nav2),
    ])
