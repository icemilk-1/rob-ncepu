"""TEB 栈配置的不变量（阶段 1/4 的离线守卫）。

这些断言锁住 2026-11-25 迁移决定：在线地图做全局结构层、未知不可通行、
局部动态层只影响局部代价地图、TEB 低速档与 0.8.4 参数约束。
"""
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
TEB = ROOT / "lite2_sim" / "hardware" / "teb"


def load(name):
    return yaml.safe_load((TEB / name).read_text(encoding="utf-8"))


def test_global_planner_never_treats_unknown_as_free():
    planner = load("global_planner_params.yaml")["GlobalPlanner"]
    assert planner["allow_unknown"] is False


def test_global_costmap_uses_live_slam_map_with_unknown_preserved():
    costmap = load("global_costmap_params.yaml")
    assert costmap["global_frame"] == "map"
    assert costmap["update_frequency"] == pytest.approx(2.0)
    assert costmap["publish_frequency"] == pytest.approx(1.0)
    assert costmap["track_unknown_space"] is True
    assert costmap["rolling_window"] is False
    assert costmap["static_layer"]["map_topic"] == "/projected_map"
    assert costmap["static_layer"]["first_map_only"] is False
    names = [plugin["name"] for plugin in costmap["plugins"]]
    assert "static_layer" in names


def test_local_costmap_is_dynamic_layer_only():
    costmap = load("local_costmap_params.yaml")
    assert costmap["global_frame"] == load("global_costmap_params.yaml")["global_frame"]
    assert costmap["rolling_window"] is True
    names = [plugin["name"] for plugin in costmap["plugins"]]
    # 局部动态层不得携带 static_layer：结构地图只由 /projected_map 提供。
    assert "static_layer" not in names
    assert "stvl_obstacle_layer" in names
    assert costmap["stvl_obstacle_layer"]["rslidar_points"]["topic"] == "/rslidar_points"
    assert costmap["stvl_obstacle_layer"]["voxel_decay"] == 8.0


def test_teb_low_speed_profile_and_084_bounds():
    teb = load("teb_local_planner_params.yaml")["TebLocalPlannerROS"]
    assert teb["odom_topic"] == "/odom"
    assert teb["include_costmap_obstacles"] is True
    assert teb["max_vel_x"] == pytest.approx(0.35)
    assert teb["max_vel_theta"] == pytest.approx(0.25)
    assert teb["xy_goal_tolerance"] == pytest.approx(0.30)
    assert teb["yaw_goal_tolerance"] == pytest.approx(0.25)
    # TEB 0.8.4 在 max_vel_x_backwards <= penalty_epsilon 时给出负边界告警。
    assert teb["penalty_epsilon"] < teb["max_vel_x_backwards"]
    assert teb["min_turning_radius"] == 0.0


def test_move_base_has_single_planner_and_recovery_fail_closed():
    params = load("move_base_params.yaml")
    assert params["base_global_planner"] == "global_planner/GlobalPlanner"
    assert load("global_planner_params.yaml")["GlobalPlanner"]["use_dijkstra"] is False
    assert load("global_planner_params.yaml")["GlobalPlanner"]["use_grid_path"] is True
    assert params["base_local_planner"] == "teb_local_planner/TebLocalPlannerROS"
    assert params["planner_frequency"] == pytest.approx(1.0)
    assert params["controller_frequency"] == pytest.approx(10.0)
    assert params["recovery_behavior_enabled"] is False


def test_launch_remaps_map_to_live_projected_map():
    text = (TEB / "move_base_teb.launch").read_text(encoding="utf-8")
    assert 'from="map" to="/projected_map"' in text
    assert 'from="cmd_vel" to="/airace/teb/cmd_vel"' in text
    assert 'name="move_base"' in text
    assert 'name="TebLocalPlannerROS/odom_topic" value="$(arg odom_topic)"' in text


def test_teb_feedback_is_opt_in_for_recorded_diagnostics():
    text = (TEB / "move_base_teb.launch").read_text(encoding="utf-8")
    assert '<arg name="publish_teb_feedback" default="false" />' in text
    assert 'name="TebLocalPlannerROS/publish_feedback" value="$(arg publish_teb_feedback)"' in text


def test_indoor_ground_times_marking_buffer_independently():
    import xml.etree.ElementTree as ET

    node = ET.parse(TEB / "move_base_teb.launch").getroot().find("node")
    indoor = next(p for p in node.findall("rosparam") if "indoor_ground" in p.get("if", ""))
    sources = yaml.safe_load(indoor.text)
    assert sources["rslidar_points"] == {"marking": False, "expected_update_rate": 0.0}
    assert sources["terrain_obstacles"]["marking"] is True
    assert sources["terrain_obstacles"]["expected_update_rate"] == 0.5
