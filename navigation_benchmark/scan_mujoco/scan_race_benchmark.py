"""Prepare official-geometry SCAN probes, compare paths and replay real LiDAR.

These are stationary snapshot and geometric tests. Stage traversal and physical
locomotion acceptance remain separate, explicit result fields.
"""

import argparse
import hashlib
import json
import math
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "lite2_sim"))
sys.path.insert(0, str(ROOT / "lite2_sim/controllers/sensor_capture"))

import mujoco
import numpy as np

from navigation_core.grid import OccupancyGrid
from navigation_core.contracts import NavigationDecisionObservation
from navigation_core.planner import plan_grid
from navigation_core.scan_adapter import ScanPlannerAdapter, sample_bspline
from navigation_core.spatial_guard import BodyEnvelope, ObservedVoxelMap, SpatialGuard, body_rotation


def write_json(path, value):
    path.write_text(json.dumps(value, indent=2, ensure_ascii=False), encoding="utf-8")


def load_config():
    return json.loads((ROOT / "lite2_sim/config/scan_race.json").read_text(encoding="utf-8"))


def envelope_guard(config):
    body = config["body_envelope"]
    return SpatialGuard(BodyEnvelope(body["lower_m"], body["upper_m"], body["margin_m"], body["provenance"]))


def support_height(model, data, xy):
    distance = mujoco.mj_ray(model, data, np.array([*xy, .65]), np.array([0., 0., -1.]),
                             np.array([0, 0, 0, 1, 0, 0], dtype=np.uint8), True, -1, None)
    return .65-distance if distance >= 0 else None


def dense_route(route, model, data):
    points = []
    for start, end in zip(route, route[1:]):
        count = max(1, int(math.ceil(np.linalg.norm(np.array(end)-start)/.05)))
        yaw = math.atan2(end[1]-start[1], end[0]-start[0])
        for xy in np.linspace(start, end, count+1):
            height = support_height(model, data, xy)
            if height is None:
                return []
            points.append([*xy, height+.33, 0, 0, yaw])
    return points


def model_data(scene_path):
    model = mujoco.MjModel.from_xml_path(str(scene_path))
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, 0)
    mujoco.mj_forward(model, data)
    return model, data


def ray_cloud(model, data, sensor):
    azimuth = np.linspace(-math.pi, math.pi, 360, endpoint=False)
    elevation = np.linspace(-math.pi/3, math.pi/3, 32)
    directions = np.stack(np.broadcast_arrays(np.cos(elevation[:, None])*np.cos(azimuth),
                         np.cos(elevation[:, None])*np.sin(azimuth),
                         np.sin(elevation[:, None])*np.ones(360)), axis=-1).reshape(-1, 3)
    distances = np.empty(len(directions))
    ids = np.empty(len(directions), dtype=np.int32)
    mujoco.mj_multiRay(model, data, np.asarray(sensor), directions.ravel(),
                      np.array([0, 0, 0, 1, 0, 0], dtype=np.uint8), True, -1,
                      ids, distances, None, len(directions), 8.)
    valid = (distances >= .08) & (distances <= 8)
    return np.asarray(sensor)+directions[valid]*distances[valid, None]


def prepare(output, scene_path):
    output.mkdir(parents=True, exist_ok=True)
    config = load_config()
    model, data = model_data(scene_path)
    cases = []
    for stage in config["stages"]:
        route = stage["route_xy_m"]
        ground = support_height(model, data, route[0])
        if ground is None:
            raise ValueError("missing spawn support for "+stage["id"])
        yaw = math.atan2(route[1][1]-route[0][1], route[1][0]-route[0][0])
        pose = [*route[0], ground+.33, 0, 0, yaw]
        sensor = [pose[0]+.243*math.cos(yaw), pose[1]+.243*math.sin(yaw), pose[2]+.058]
        cloud = ray_cloud(model, data, sensor)
        filename = stage["id"]+".npz"
        np.savez_compressed(output/filename, xyz_world_m=cloud)
        reference = [[*xy, support_height(model, data, xy)] for xy in route]
        case = dict(id=stage["id"], arrays=filename, body_pose_xyzrpy=pose,
                    sensor_position_world_m=sensor, reference_path_xyz_m=reference,
                    expected=stage["expected"], source="official_mujoco_static_geometry",
                    reference_height_source="evaluation_only_ground_truth_support_probe",
                    traversal_passed=None, physical_gait_validated=False)
        cases.append(case)
    write_json(output/"inputs.json", dict(cases=cases, scene_xml=str(scene_path.resolve()),
               scene_sha256=hashlib.sha256(scene_path.read_bytes()).hexdigest(),
               field_bounds_xy_m=config["field_bounds_xy_m"],
               sensor_scope="ideal_32_layer_120_degree_vertical_FOV_pending_hardware_calibration"))
    print("Prepared", len(cases), "official-scene probes", flush=True)


def truth_clearance(model, data, poses):
    if not poses:
        return dict(samples=0, collision_samples=None, minimum_clearance_m=None)
    probe = model.geom("navigation_envelope").id
    environment = np.flatnonzero((model.geom_group == 3) & ((model.geom_contype != 0) | (model.geom_conaffinity != 0)))
    minimum = 2.
    collisions = 0
    hit_names = set()
    per_sample = []
    for pose in poses:
        data.geom_xpos[probe] = pose[:3]
        data.geom_xmat[probe] = body_rotation(pose).ravel()
        distance = np.linalg.norm(data.geom_xpos[environment]-pose[:3], axis=1)
        nearby = environment[distance <= model.geom_rbound[environment]+1.0]
        current = 2.
        for index in nearby:
            gap = mujoco.mj_geomDistance(model, data, probe, int(index), 2., None)
            current = min(current, gap)
            if gap <= 0:
                hit_names.add(model.geom(int(index)).name)
        minimum = min(minimum, current)
        collisions += current <= 0
        per_sample.append(current)
    return dict(samples=len(poses), collision_samples=int(collisions), minimum_clearance_m=minimum,
                collision_geometries=sorted(hit_names), per_sample_clearance_m=per_sample,
                scope="existing_navigation_envelope_against_original_official_collision_geometries",
                full_robot_and_legs_validated=False)


def observed_grid(case, cloud, config):
    grid = OccupancyGrid([26, 22], .1)
    pose = case["body_pose_xyzrpy"]
    sensor = np.asarray(case["sensor_position_world_m"])
    delta = cloud-sensor
    # Existing known-free A* at the frozen official default total radius .60 m.
    obstacle = (cloud[:, 2] > pose[2]-.33+.04) & (cloud[:, 2] < pose[2]-.33+.58)
    points = [(float(p[0]), float(p[1]), bool(hit)) for p, hit in zip(delta, obstacle)]
    grid.integrate(points, [sensor[0], sensor[1], 0], (0, 0), 8, .08)
    started = time.perf_counter()
    plan = plan_grid(grid, pose[:2], case["reference_path_xyz_m"][-1][:2], .60, .7)
    return plan, (time.perf_counter()-started)*1000


def analyze(output, upstream_path):
    inputs = json.loads((output/"inputs.json").read_text(encoding="utf-8"))
    config = load_config()
    model, data = model_data(Path(inputs["scene_xml"]))
    upstream = {row["id"]: row for row in json.loads(upstream_path.read_text())} if upstream_path.is_file() else {}
    rows = []
    for case in inputs["cases"]:
        cloud = np.load(output/case["arrays"])["xyz_world_m"]
        map_arrays = np.load(output/case.get("map_arrays", case["arrays"]))
        map_cloud = map_arrays["xyz_world_m"]
        support_mask = map_arrays["support_mask"] if "support_mask" in map_arrays else None
        started = time.perf_counter()
        voxels = ObservedVoxelMap(config["voxel_resolution_m"], "map", 0)
        voxels.integrate_rays(case["sensor_position_world_m"], map_cloud, max_range_m=5.0,
                              support_mask=support_mask)
        mapping_ms = (time.perf_counter()-started)*1000
        guard = envelope_guard(config)
        route = dense_route([point[:2] for point in case["reference_path_xyz_m"]], model, data)
        reference_truth = truth_clearance(model, data, route)
        reference_verdicts = [guard.check([pose], voxels, 0, "map") for pose in route]
        reference_truth["collision_false_negative_samples"] = sum(
            gap <= 0 and verdict["safe"] for gap, verdict in
            zip(reference_truth["per_sample_clearance_m"], reference_verdicts))
        reference_truth["occupied_rejection_samples"] = sum(
            verdict["reason"] == "occupied_body_volume" for verdict in reference_verdicts)
        reference_truth["unknown_rejection_samples"] = sum(
            verdict["reason"] == "unknown_body_volume" for verdict in reference_verdicts)
        baseline, planning_ms = observed_grid(case, cloud, config)
        baseline_poses = dense_route(baseline.path, model, data) if len(baseline.path)>1 else []
        scan = upstream.get(case["id"], {})
        scan_poses = []
        scan_hold_poses = []
        if scan.get("trajectories"):
            trajectory = scan["trajectories"][0]
            _, points = sample_bspline(trajectory["pos_pts"], trajectory["knots"], trajectory["order"])
            sampled_poses = []
            for index, point in enumerate(points):
                direction = np.asarray(points[min(index+1, len(points)-1)])-points[max(index-1, 0)]
                sampled_poses.append([*point, 0, 0, math.atan2(direction[1], direction[0])])
            displacement = float(np.max(np.linalg.norm(np.asarray(points)-np.asarray(points[0]), axis=1)))
            if displacement < .001:
                scan_hold_poses = sampled_poses
            else:
                scan_poses = sampled_poses
        branches = {}
        for name, poses in (("existing_astar", baseline_poses), ("scan_planner", scan_poses)):
            started = time.perf_counter()
            checked = guard.check([case["body_pose_xyzrpy"]]+poses, voxels, 0, "map") if poses else None
            check_ms = (time.perf_counter()-started)*1000
            truth = truth_clearance(model, data, poses)
            false_negatives = 0
            measured = 0
            # Evaluate every pose separately to measure collision misses even
            # when the whole-route guard has already rejected the start volume.
            for pose, gap in zip(poses, truth.get("per_sample_clearance_m", [])):
                verdict = guard.check([pose], voxels, 0, "map")
                measured += gap <= 0
                false_negatives += gap <= 0 and verdict["safe"]
            branches[name] = dict(candidate_kind=("motion" if poses else
                        "stationary_hold" if name == "scan_planner" and scan_hold_poses else "none"),
                        path_points=len(poses), spatial_guard=checked,
                        guard_time_ms=check_ms, truth=truth, collision_positive_samples=int(measured),
                        false_negative_samples=int(false_negatives), traversal_passed=None)
        observation = NavigationDecisionObservation(0, "offline_snapshot", "official_probe",
                    pose_map=[*case["body_pose_xyzrpy"][:2], case["body_pose_xyzrpy"][5]],
                    pose_map_valid=True, pose_map_timestamp_s=0, map_frame_id="map",
                    map_version=case["id"]+"_snapshot", path_version=case["id"]+"_route",
                    path_frame_id="map", goal=case["reference_path_xyz_m"][-1][:2],
                    metadata=dict(body_pose_xyzrpy=case["body_pose_xyzrpy"], spatial_map=voxels,
                                  support_valid=case.get("support_valid") is True))
        if scan_poses or scan_hold_poses:
            adapted_poses = scan_poses or scan_hold_poses
            observation.metadata["scan_trajectory"] = dict(session_id="official_probe",
                        path_version=observation.path_version, map_version=observation.map_version,
                        frame_id="map", clock_id="offline_snapshot", timestamp_s=0,
                        poses_xyzrpy=adapted_poses)
        adapter_output = ScanPlannerAdapter({}, guard).step(observation)
        rows.append(dict(id=case["id"], expected=case["expected"],
                    reference_geometry=reference_truth, voxel_mapping_ms=mapping_ms,
                    occupied_voxels=(int(np.count_nonzero(voxels._dense_state == 2))
                                     if voxels._dense_state is not None else len(voxels.occupied)),
                    free_voxels=(int(np.count_nonzero(voxels._dense_state == 1))
                                 if voxels._dense_state is not None else len(voxels.free)),
                    existing_astar_status=baseline.status, existing_astar_plan_ms=planning_ms,
                    scan_status=scan.get("status", "not_run"),
                    scan_input_to_trajectory_ms=scan.get("input_to_first_trajectory_ms"), branches=branches,
                    navigation_core_shadow=dict(status=adapter_output.status, reason=adapter_output.reason,
                                                suggestion=[adapter_output.command.linear_x_m_s,
                                                            adapter_output.command.angular_z_rad_s],
                                                would_send=[0, 0], motion_output_enabled=False),
                    segment_acceptance="pending_closed_loop_traversal_and_safety_validation"))
        write_json(output/"segment_results.json", rows)
        print(case["id"], baseline.status, scan.get("status", "not_run"), flush=True)
    return rows


def replay_real(output):
    """Recorded LiDAR shadow guard. Missing synchronized pose stays missing."""
    source = ROOT/"navigation_benchmark/results/p5_real_calibration/recordings/20261116_204729/extracted"
    index = json.loads((source/"index.json").read_text(encoding="utf-8"))
    config = load_config()
    rows = []
    upstream_cases = []
    for row in index["rows"]:
        if row.get("topic") != "/rslidar_points":
            continue
        arrays = np.load(source/row["array_file"])
        key = "xyz" if "xyz" in arrays else "xyz_m"
        xyz = np.asarray(arrays[key], dtype=float)
        xyz = xyz[np.isfinite(xyz).all(axis=1)]
        # The frozen existing static TF is used solely for local-frame replay.
        # Odom/time/TF calibration evidence is absent from this extracted index.
        xyz_body = xyz+np.array([.243, 0, .058])
        started = time.perf_counter()
        voxels = ObservedVoxelMap(config["voxel_resolution_m"], "base_link", row["stamp_s"])
        voxels.integrate_rays([.243, 0, .058], xyz_body, max_range_m=5.0)
        map_ms = (time.perf_counter()-started)*1000
        poses = [[0, 0, 0, 0, 0, 0], [.15, 0, 0, 0, 0, 0]]
        started = time.perf_counter()
        checked = envelope_guard(config).check(poses, voxels, row["stamp_s"], "base_link")
        rows.append(dict(array_file=row["array_file"], timestamp_s=row["stamp_s"],
                         frame_id=row["frame_id"], points=len(xyz), guard=checked,
                         voxel_mapping_ms=map_ms, guard_time_ms=(time.perf_counter()-started)*1000,
                         synchronized_map_pose_available=False, motion_output_enabled=False,
                         would_send=[0, 0], false_negative_samples=None,
                         reason="local_sensor_replay_only_missing_synchronized_pose_and_collision_truth"))
        write_json(output/"real_lidar_shadow.json", dict(source=str(source), rows=rows,
                   scope="recorded_local_frame_shadow_guard", scan_planner_closed_loop_validated=False))
    print("Replayed", len(rows), "recorded raw LiDAR frames", flush=True)
    return rows


def prepare_real(output):
    source = ROOT/"navigation_benchmark/results/p5_real_calibration/recordings/20261116_204729"
    index = json.loads((source/"extracted/index.json").read_text(encoding="utf-8"))
    odometry = [row for row in map(json.loads, (source/"samples.jsonl").open(encoding="utf-8"))
                if row.get("topic") == "/odom" and "xyz" in row and "quat" in row]
    stamps = np.array([row["stamp_s"] for row in odometry])
    clouds = [row for row in index["rows"] if row.get("topic") == "/rslidar_points"]
    synchronized = [row for row in clouds if np.min(np.abs(stamps-row["stamp_s"])) <= .1]
    if not synchronized:
        raise ValueError("recorded clouds have no odometry within 100 ms")
    selected = [synchronized[0], synchronized[len(synchronized)//2], synchronized[-1]]
    output.mkdir(parents=True, exist_ok=True)
    cases = []
    for index_number, row in enumerate(selected):
        odom = odometry[int(np.argmin(np.abs(stamps-row["stamp_s"])))]
        age = abs(odom["stamp_s"]-row["stamp_s"])
        if age > .1:
            raise ValueError("recorded cloud has no odometry within 100 ms")
        x, y, z, w = odom["quat"]
        roll = math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y))
        pitch = math.asin(np.clip(2*(w*y-z*x), -1, 1))
        yaw = math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))
        pose = [*odom["xyz"], roll, pitch, yaw]
        rotation = body_rotation(pose)
        sensor = np.asarray(odom["xyz"])+rotation @ np.array([.243, 0, .058])
        xyz = np.load(source/"extracted"/row["array_file"])["xyz"]
        xyz = xyz[np.isfinite(xyz).all(axis=1)]
        world = xyz @ rotation.T + sensor
        filename = "real_%02d.npz" % index_number
        np.savez_compressed(output/filename, xyz_world_m=world)
        end = np.asarray(odom["xyz"])+rotation @ np.array([.5, 0, 0])
        cases.append(dict(id="real_%02d" % index_number, arrays=filename,
                     body_pose_xyzrpy=pose, sensor_position_world_m=sensor.tolist(),
                     reference_path_xyz_m=[[*odom["xyz"][:2], odom["xyz"][2]-.33],
                                           [*end[:2], end[2]-.33]],
                     source_array=row["array_file"], source_stamp_s=row["stamp_s"],
                     odom_stamp_s=odom["stamp_s"], synchronization_error_s=age,
                     source_frame="odom", planner_frame_alias="map",
                     source="recorded_stationary_lite2_raw_lidar_and_nearest_recorded_odometry",
                     support_valid=False, reference_height_source="diagnostic_body_height_assumption",
                     motion_output_enabled=False))
    write_json(output/"inputs.json", dict(cases=cases, scope="stationary_recorded_upstream_planner_shadow",
               source_recording=str(source), no_live_motion=True, raw_frames=len(clouds),
               synchronized_frames=len(synchronized), rejected_unsynchronized_frames=len(clouds)-len(synchronized)))
    print("Prepared", len(cases), "recorded-cloud upstream shadow probes", flush=True)


def analyze_real(output):
    from dataclasses import asdict
    from host_ui.app.config import DEFAULTS
    from host_ui.app.state import SafetyCore
    config = load_config()
    cases = json.loads((output/"inputs.json").read_text())["cases"]
    upstream = {row["id"]: row for row in json.loads((output/"ros/upstream_results.json").read_text())}
    raw_sync_path = output.parent/"real_lidar_tf_revalidated_shadow.json"
    raw_sync_rows = {}
    if raw_sync_path.exists():
        raw_sync_rows = {row["array_file"]: row for row in
                         json.loads(raw_sync_path.read_text(encoding="utf-8"))["frames"]}
    results = []
    for case in cases:
        stamp = case["source_stamp_s"]
        cloud = np.load(output/case["arrays"])["xyz_world_m"]
        raw = upstream[case["id"]]
        synced = raw_sync_rows.get(case["source_array"])
        # The earlier shadow preparation used samples.jsonl, which can contain
        # pose records not present in the ROS bag. For the P6 revalidation, use
        # only an odom pose and TF chain recovered at the raw cloud stamp.
        if synced is None or synced.get("pose_stamp_s") is None or synced.get("status") == "stale_pose_rejected":
            results.append(dict(id=case["id"], raw_cloud_stamp_s=stamp,
                    raw_bag_array=case["source_array"],
                    raw_bag_pose_stamp_s=None if synced is None else synced.get("pose_stamp_s"),
                    raw_bag_pose_age_ms=None if synced is None else synced.get("pose_age_ms"),
                    raw_tf_pose_valid=False, upstream_status_not_counted=raw["status"],
                    upstream_candidate_count_not_counted=raw["diagnostics"]["candidate_generation_count"],
                    candidate_generation_count=0, candidate_rejection_counts={},
                    first_rejection_reason="raw_tf_pose_unavailable_at_cloud_stamp",
                    planning_latency_ms=None,
                    input_validity=dict(cloud_finite=True, cloud_stamp_finite=True,
                                        raw_bag_pose_available=False, tf_at_cloud_stamp=False,
                                        planner_result_input_pose_authoritative=False),
                    failure_classifications=["7_raw_bag_tf_pose_missing_at_cloud_stamp"],
                    navigation_core_status="input_rejected",
                    navigation_core_reason="raw_tf_pose_unavailable_at_cloud_stamp",
                    motion_output_enabled=False, would_send=[0, 0],
                    scope="raw_bag_time_tf_gate_before_planner_candidate"))
            continue
        body_pose = synced["body_pose_xyzrpy"]
        sensor_origin = synced["sensor_origin_odom_m"]
        voxels = ObservedVoxelMap(config["voxel_resolution_m"], "odom", stamp)
        voxels.integrate_rays(sensor_origin, cloud, max_range_m=5.0)
        poses = []
        if raw["trajectories"]:
            spline = raw["trajectories"][0]
            _, points = sample_bspline(spline["pos_pts"], spline["knots"], spline["order"])
            for index, point in enumerate(points):
                direction = np.asarray(points[min(index+1, len(points)-1)])-points[max(index-1, 0)]
                yaw = math.atan2(direction[1], direction[0]) if np.linalg.norm(direction[:2]) > 1e-5 else body_pose[5]
                poses.append([*point, *body_pose[3:5], yaw])
        direct_guard = None
        direct_guard_ms = None
        if poses:
            started = time.perf_counter()
            direct_guard = envelope_guard(config).check(np.vstack((body_pose, poses)), voxels,
                                                         stamp, "odom", support_valid=False)
            direct_guard_ms = (time.perf_counter()-started)*1000
        observation = NavigationDecisionObservation(stamp, "recorded_ros", "stationary_recording",
             pose_map=[*body_pose[:2], body_pose[5]],
             pose_map_valid=True, pose_map_timestamp_s=synced["pose_stamp_s"], map_frame_id="odom",
             map_version=case["id"], path_version=case["id"], path_frame_id="odom",
             goal=case["reference_path_xyz_m"][-1][:2],
             metadata=dict(body_pose_xyzrpy=body_pose, spatial_map=voxels,
                           support_valid=False))
        if poses:
            observation.metadata["scan_trajectory"] = dict(session_id=observation.session_id,
                       path_version=case["id"], map_version=case["id"], clock_id="recorded_ros",
                       frame_id="odom", timestamp_s=stamp, poses_xyzrpy=poses)
        result = ScanPlannerAdapter({}, envelope_guard(config)).step(observation)
        safety = SafetyCore(DEFAULTS["limits"], DEFAULTS["safety"])
        safety.set_nav_command(result.command.linear_x_m_s, result.command.angular_z_rad_s, active=True)
        # The source clock of SDK state is independent of ROS time. This replay
        # supplies no invented Host-monotonic state frame or execution link.
        decision = safety.tick(stamp, None, False)
        if result.reason == "scan_stationary_hold":
            failure_classifications = ["2_no_local_motion_trajectory_candidate",
                                       "4_optimizer_seed_rejected_by_inflated_occupancy",
                                       "5_current_body_pose_hits_occupied_or_unknown_volume"]
        elif not result.command.is_zero:
            failure_classifications = []
        else:
            failure_classifications = ["6_observed_3d_map_or_support_contract_rejected_candidate"]
        if decision.zero_reason == "state_timeout":
            failure_classifications.append("9_safetycore_state_timeout")
        results.append(dict(id=case["id"], synchronization_error_s=case["synchronization_error_s"],
                    raw_bag_array=case["source_array"], raw_cloud_stamp_s=stamp,
                    raw_bag_pose_stamp_s=synced["pose_stamp_s"],
                    raw_bag_pose_age_ms=synced["pose_age_ms"], raw_tf_pose_valid=True,
                    candidate_generation_count=raw["diagnostics"]["candidate_generation_count"],
                    stationary_hold_count=raw["diagnostics"]["received_stationary_hold_count"],
                    candidate_rejection_counts=raw["diagnostics"]["candidate_rejection_counts"],
                    first_rejection_reason=raw["diagnostics"]["first_rejection_reason"],
                    planning_latency_ms=raw["input_to_first_trajectory_ms"],
                    input_validity=dict(cloud_finite=True, cloud_stamp_finite=True,
                                        raw_bag_pose_available=True, tf_at_cloud_stamp=True,
                                        map_frame="odom", support_valid=False,
                                        body_pose_finite=bool(np.isfinite(body_pose).all()),
                                        map_is_fresh=True),
                    failure_classifications=failure_classifications,
                    upstream_status=raw["status"], navigation_core_status=result.status,
                    navigation_core_reason=result.reason, safety_core=asdict(decision),
                    direct_observed_map_trajectory_guard=direct_guard,
                    direct_observed_map_trajectory_guard_ms=direct_guard_ms,
                    motion_output_enabled=False, would_send=[0, 0],
                    historical_motion_authorized=False, support_valid=False,
                    scope="raw_bag_synchronized_stationary_scan_to_navigation_core_to_safetycore"))
    write_json(output/"pipeline_shadow.json", results)
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("prepare", "analyze", "real-shadow", "real-prepare", "real-analyze"))
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--scene", type=Path)
    parser.add_argument("--upstream-results", type=Path)
    args = parser.parse_args()
    if args.mode == "prepare":
        if args.scene is None:
            parser.error("--scene required")
        prepare(args.output, args.scene)
    elif args.mode == "analyze":
        analyze(args.output, args.upstream_results or args.output/"ros/upstream_results.json")
    elif args.mode == "real-prepare":
        prepare_real(args.output)
    elif args.mode == "real-analyze":
        analyze_real(args.output)
    else:
        args.output.mkdir(parents=True, exist_ok=True)
        replay_real(args.output)


if __name__ == "__main__":
    main()
