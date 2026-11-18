"""Run the unchanged upstream ROS1 planner on recorded, file-bound snapshots.

All ROS traffic stays on loopback with a private master. No robot transport is
imported. The upstream controller and simulator are never launched.
"""

import argparse
from collections import Counter
import json
import os
from pathlib import Path
import resource
import subprocess
import time
import xml.etree.ElementTree as ET

import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path as RosPath
from sensor_msgs.msg import PointCloud2
from sensor_msgs import point_cloud2
from std_msgs.msg import Header
from scan_planner.msg import Bspline


def run_case(case, source, output, upstream, executable, observe_s=5.0, retry_limit=8):
    params = ET.parse(upstream / "src/planner/plan_manage/launch/advanced_param.xml").getroot()
    node = params.find("node")
    # Numeric/string parameters independent of launch substitutions.
    for param in node.findall("param"):
        value = param.attrib["value"]
        if "$(" in value:
            continue
        if value in ("true", "false"):
            value = value == "true"
        else:
            try:
                value = float(value) if "." in value else int(value)
            except ValueError:
                pass
        rospy.set_param("/scan_planner_node/"+param.attrib["name"], value)
    overrides = {
        "fsm/navi_mode": 3, "fsm/is_real_world": True,
        # Bound the probe while allowing enough cycles to observe stable
        # planning behavior. This affects only offline diagnostics.
        "fsm/max_replan_fail_count": retry_limit,
        "grid_map/sensor_type": "lidar", "grid_map/cloud_is_world": True,
        "grid_map/need_extrinsic": False, "grid_map/body_height": .33,
        "manager/max_vel": .15, "manager/max_acc": .35,
        "manager/planning_horizon": 3.5,
        # advanced_param.xml uses a launch substitution here; the offline
        # parser cannot resolve it and otherwise leaves the FSM default -1.
        "fsm/planning_horizon": 3.5,
        "optimization/max_vel": .15, "optimization/max_acc": .35,
        # Cover the unchanged existing .60 x .44 body envelope with its .08
        # margin using a conservative double-cylinder, without shrinking it.
        "grid_map/double_cylinder_radius": .38,
        "grid_map/double_cylinder_offset": .18,
        "grid_map/obstacles_inflation_z_up": .31,
        "grid_map/obstacles_inflation_z_down": .31,
        "grid_map/frame_id": "map",
    }
    for name, value in overrides.items():
        rospy.set_param("/scan_planner_node/"+name, value)
    rospy.set_param("/body_pose_topic", "/scan_input/body_pose")
    arrays = np.load(source / case["arrays"])
    xyz = arrays["xyz_world_m"]
    pose = case["body_pose_xyzrpy"]
    sensor = case["sensor_position_world_m"]
    route = case["reference_path_xyz_m"]
    received = []
    def callback(msg):
        points = np.array([[p.x, p.y, p.z] for p in msg.pos_pts])
        displacement = (float(np.max(np.linalg.norm(points-points[0], axis=1)))
                        if len(points) else 0.0)
        kind = "empty_trajectory" if not len(points) else (
            "stationary_hold" if displacement < 1e-4 else "motion_candidate")
        received.append(dict(order=msg.order, traj_id=msg.traj_id,
                             start_time_s=msg.start_time.to_sec(), knots=list(msg.knots),
                             pos_pts=[[p.x, p.y, p.z] for p in msg.pos_pts],
                             received_monotonic_s=time.monotonic(), kind=kind,
                             max_control_point_displacement_m=displacement))
    subscriber = rospy.Subscriber("/planning/bspline", Bspline, callback, queue_size=10)
    body_pub = rospy.Publisher("/scan_input/body_pose", Odometry, queue_size=1)
    sensor_pub = rospy.Publisher("/grid_map/sensor_pose", Odometry, queue_size=1)
    cloud_pub = rospy.Publisher("/grid_map/cloud", PointCloud2, queue_size=1)
    path_pub = rospy.Publisher("/initial_path", RosPath, queue_size=1, latch=True)
    log_path = output / (case["id"]+"_upstream.log")
    started = time.monotonic()
    rss_max_kib = 0
    cpu_before = resource.getrusage(resource.RUSAGE_CHILDREN)
    with log_path.open("w") as log:
        process = subprocess.Popen([str(executable), "__name:=scan_planner_node",
                                    "/grid_map/body_pose:=/scan_input/body_pose"], stdout=log, stderr=log)
        try:
            deadline = time.monotonic()+15
            sent_path = False
            path_time = None
            warmup_started = time.monotonic()
            while time.monotonic() < deadline and process.poll() is None:
                try:
                    status_text = Path("/proc/%d/status" % process.pid).read_text()
                    rss = next(line for line in status_text.splitlines() if line.startswith("VmRSS:"))
                    rss_max_kib = max(rss_max_kib, int(rss.split()[1]))
                except (OSError, StopIteration):
                    pass
                stamp = rospy.Time.now()
                body = Odometry()
                body.header = Header(stamp=stamp, frame_id="map")
                body.child_frame_id = "base_link"
                body.pose.pose.position.x, body.pose.pose.position.y, body.pose.pose.position.z = pose[:3]
                yaw = pose[5]
                body.pose.pose.orientation.z = float(np.sin(yaw/2))
                body.pose.pose.orientation.w = float(np.cos(yaw/2))
                body_pub.publish(body)
                sensor_odom = Odometry()
                sensor_odom.header = body.header
                sensor_odom.pose.pose.position.x, sensor_odom.pose.pose.position.y, sensor_odom.pose.pose.position.z = sensor
                sensor_odom.pose.pose.orientation.w = 1.0
                sensor_pub.publish(sensor_odom)
                cloud_pub.publish(point_cloud2.create_cloud_xyz32(body.header, xyz))
                if time.monotonic()-warmup_started > 2.5 and not sent_path:
                    path = RosPath(header=body.header)
                    for point in route:
                        waypoint = PoseStamped(header=body.header)
                        waypoint.pose.position.x, waypoint.pose.position.y, waypoint.pose.position.z = point
                        waypoint.pose.orientation.w = 1.0
                        path.poses.append(waypoint)
                    path_pub.publish(path)
                    path_time = time.monotonic()
                    sent_path = True
                # Continue publishing synchronized observations after the
                # first spline so we can see replan failure and hold behavior.
                if sent_path and path_time is not None and time.monotonic()-path_time >= observe_s:
                    break
                time.sleep(.1)
            motion = [row for row in received if row["kind"] == "motion_candidate"]
            holds = [row for row in received if row["kind"] == "stationary_hold"]
            status = ("motion_candidate_observed" if motion else
                      "stationary_hold_only" if holds else
                      "planner_exited" if process.poll() is not None else
                      "no_motion_output_observed" if sent_path else "no_reference_observed")
            result = dict(id=case["id"], status=status, points=len(xyz), trajectories=received,
                          trajectory_messages=len(received), motion_messages=len(motion), hold_messages=len(holds),
                          input_to_first_trajectory_ms=None if not received or path_time is None else
                          (received[0]["received_monotonic_s"]-path_time)*1000,
                          input_to_first_motion_ms=None if not motion or path_time is None else
                          (motion[0]["received_monotonic_s"]-path_time)*1000,
                          post_path_observation_s=observe_s, retry_limit=retry_limit,
                          wall_time_s=time.monotonic()-started, post_path_wall_time_s=(
                              None if path_time is None else time.monotonic()-path_time),
                          process_exit_code=process.poll(),
                          motion_output_enabled=False, parameters=overrides)
        finally:
            process.terminate()
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
            subscriber.unregister()
            for pub in (body_pub, sensor_pub, cloud_pub, path_pub):
                pub.unregister()
    cpu_after = resource.getrusage(resource.RUSAGE_CHILDREN)
    result["planner_peak_sampled_rss_kib"] = rss_max_kib
    result["planner_cpu_time_s"] = (cpu_after.ru_utime+cpu_after.ru_stime
                                     -cpu_before.ru_utime-cpu_before.ru_stime)
    log_text = log_path.read_text(errors="replace")
    replan_attempts = log_text.count("[rebo replan]")
    diagnostics = Counter()
    if "Unable to generate global trajectory" in log_text:
        diagnostics["global_reference_generation_failed"] += 1
    if "no nearby collision-free point was found" in log_text or "Target is occupied" in log_text:
        diagnostics["global_target_occupied"] += 1
    if "First 3 control points in obstacles" in log_text:
        diagnostics["trajectory_initial_control_points_colliding"] += log_text.count(
            "First 3 control points in obstacles")
    if "Close to goal" in log_text:
        diagnostics["local_target_collapsed_to_start"] += log_text.count("Close to goal")
    if "no /grid_map/sensor_pose yet" in log_text:
        diagnostics["missing_sensor_pose"] += log_text.count("no /grid_map/sensor_pose yet")
    if "Replan failed" in log_text:
        diagnostics["bounded_replan_exhausted"] += 1
    if holds:
        diagnostics["emergency_stationary_hold"] += len(holds)
    classifications = []
    if not sent_path:
        classifications.append("1_no_global_reference_path")
    elif "Unable to generate global trajectory" in log_text:
        classifications.append("1_global_reference_generation_failed")
    if replan_attempts and not motion:
        classifications.append("2_no_local_motion_trajectory_candidate")
    if diagnostics["trajectory_initial_control_points_colliding"]:
        classifications.append("4_optimizer_seed_rejected_by_inflated_occupancy")
    if diagnostics["global_target_occupied"]:
        classifications.append("5_goal_or_current_route_cell_occupied")
    if diagnostics["missing_sensor_pose"]:
        classifications.append("6_sensor_pose_startup_readiness_warning")
    if not motion and path_time is not None and time.monotonic()-path_time >= 14.5:
        classifications.append("8_planning_observation_deadline_exceeded")
    rejection_markers = (
        ("global_target_occupied", "Target is occupied"),
        ("global_target_occupied", "no collision-free point was found"),
        ("global_reference_generation_failed", "Unable to generate global trajectory"),
        ("trajectory_initial_control_points_colliding", "First 3 control points in obstacles"),
        ("local_target_collapsed_to_start", "Close to goal"),
    )
    first_rejection = min(
        ((log_text.find(marker), name) for name, marker in rejection_markers
         if log_text.find(marker) >= 0), default=(None, "none"), key=lambda item: item[0])
    result["diagnostics"] = dict(global_reference_path_published=sent_path,
        global_reference_generation_failed="Unable to generate global trajectory" in log_text,
        local_replan_attempts=replan_attempts, candidate_generation_count=len(motion),
        received_stationary_hold_count=len(holds), candidate_rejection_counts=dict(diagnostics),
        first_rejection_reason=(first_rejection[1] if first_rejection[0] is not None else
            "none" if motion else "no_rejection_logged_before_observation_end"),
        failure_classifications=classifications,
        input_validity=dict(body_pose_finite=bool(np.isfinite(pose).all()),
            sensor_position_finite=bool(np.isfinite(sensor).all()),
            all_cloud_points_finite=bool(np.isfinite(xyz).all()), point_count=len(xyz),
            reference_path_points=len(route), frame_id="map", source_clock="ROS time",
            tf_timestamp_coherence_tested=False, map_freshness_tested=False),
        not_assessed=["7_tf_or_timestamp_rejection", "9_safetycore_or_execution_gate",
                      "10_race_stage_motion_authorization"],
        planner_wall_observation_s=result.get("post_path_wall_time_s"),
        planner_cpu_time_s=result.get("planner_cpu_time_s"),
        peak_sampled_rss_kib=result.get("planner_peak_sampled_rss_kib"))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--inputs", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--upstream", type=Path, required=True)
    parser.add_argument("--executable", type=Path, required=True)
    parser.add_argument("--observe-s", type=float, default=5.0)
    parser.add_argument("--retry-limit", type=int, default=8)
    args = parser.parse_args()
    if os.environ.get("ROS_MASTER_URI") != "http://127.0.0.1:11381":
        parser.error("this offline probe requires its private loopback ROS master on port 11381")
    args.output.mkdir(parents=True, exist_ok=True)
    rospy.init_node("scan_offline_probe", anonymous=True, disable_signals=True)
    cases = json.loads(args.inputs.read_text())["cases"]
    results = []
    for case in cases:
        result = run_case(case, args.inputs.parent, args.output, args.upstream, args.executable,
                          observe_s=args.observe_s, retry_limit=args.retry_limit)
        results.append(result)
        (args.output / "upstream_results.json").write_text(json.dumps(results, indent=2))
        print(case["id"], result["status"], flush=True)


if __name__ == "__main__":
    main()
