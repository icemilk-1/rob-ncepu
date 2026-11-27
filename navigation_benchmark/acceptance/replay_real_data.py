"""Replay recorded Lite2 data offline and report navigation diagnostics.

This module intentionally imports no robot transport or SDK code.
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import statistics
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from host_ui.app.nav import plan_path
from host_ui.app.types import GridMap
from navigation_core.pure_pursuit import PurePursuitController
from navigation_core.contracts import NavigationDecisionObservation


def _json(path: Path):
    return json.loads(path.read_text(encoding="utf-8"))


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def _diagnose_stationary(path: Path) -> dict:
    document = _json(path)
    samples = document["samples"]
    poses = [sample["localization"] for sample in samples
             if sample.get("localization", {}).get("valid")]
    if not poses:
        raise ValueError("stationary dataset contains no valid localization samples")
    times = sorted(float(sample["time"]) for sample in samples)
    xs = [float(pose["x"]) for pose in poses]
    ys = [float(pose["y"]) for pose in poses]
    yaws = [float(pose["yaw_deg"]) for pose in poses]
    return {
        "sample_count": len(samples), "valid_pose_count": len(poses),
        "invalid_pose_count": len(samples) - len(poses),
        "timestamp_order_was_monotonic": all(
            float(left["time"]) <= float(right["time"])
            for left, right in zip(samples, samples[1:])),
        "largest_sample_interval_s": max(
            (right - left for left, right in zip(times, times[1:])), default=0.0),
        "duration_s": times[-1] - times[0],
        "x_range_m": max(xs) - min(xs), "y_range_m": max(ys) - min(ys),
        "yaw_range_deg": max(yaws) - min(yaws),
        "median_sample_interval_s": statistics.median(
            right - left for left, right in zip(times, times[1:])),
        "onsite_confirmation": document.get("onsite_confirmation"),
    }


def _diagnose_map(path: Path) -> dict:
    document = _json(path)
    source = document["map"]
    grid = GridMap(int(source["width"]), int(source["height"]),
                   float(source["resolution"]), tuple(source["origin"]),
                   data=bytes(int(value) & 0xff for value in source["data"]))
    pose_record = document["pose"]
    pose = (float(pose_record["x"]), float(pose_record["y"]),
            float(pose_record["yaw_deg"]))
    start = grid.world_to_index(*pose[:2])
    goal_xy = document.get("replay_goal", [pose[0] + 1.0, pose[1]])
    goal = grid.world_to_index(*goal_xy)
    inflation = float(document.get("replay_inflate_m", 0.30))
    result = plan_path(grid, pose[:2], goal_xy, inflation, False)
    occupied = []
    yaw = math.radians(pose[2])
    for index, value in enumerate(grid.data):
        if value == 255 or value < 50:
            continue
        x, y = grid.cell_center(index % grid.width, index // grid.width)
        dx, dy = x - pose[0], y - pose[1]
        occupied.append({"distance": math.hypot(dx, dy),
                         "body_x": math.cos(yaw) * dx + math.sin(yaw) * dy,
                         "body_y": -math.sin(yaw) * dx + math.cos(yaw) * dy})
    if not occupied:
        raise ValueError("diagnostic map contains no occupied cells")
    nearest = min(occupied, key=lambda item: item["distance"])
    return {
        "pose_frame": pose_record.get("frame"), "pose_valid": pose_record.get("valid"),
        "pose_map": pose, "grid_resolution_m": grid.resolution,
        "grid_origin": grid.origin, "start_cell": start, "goal_cell": goal,
        "inflation_m": inflation, "start_cell_value": grid.at(*start),
        "plan_ok": result.ok, "plan_reason": result.reason,
        "nearest_occupied_distance_m": float(nearest["distance"]),
        "nearest_distance_source": "recomputed from occupied grid cell centers and saved pose",
        "nearest_occupied_body_xy_m": [nearest["body_x"], nearest["body_y"]],
        "scope": "saved-map diagnostic; no synchronized raw sensor replay",
    }


def _load_saved_map(path: Path) -> tuple[GridMap, dict]:
    document = _json(path)
    source = document["map"]
    grid = GridMap(int(source["width"]), int(source["height"]),
                   float(source["resolution"]), tuple(source["origin"]),
                   data=bytes(int(value) & 0xff for value in source["data"]))
    return grid, document


def _read_session(path: Path) -> tuple[list[dict], dict]:
    rows = [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines() if line.strip()]
    if not rows:
        raise ValueError("session telemetry is empty")
    metadata_path = path.with_name("meta.json")
    metadata = _json(metadata_path) if metadata_path.exists() else {}
    return rows, metadata


def _diagnose_navigation_trace(path: Path) -> tuple[dict, list[dict]]:
    """Summarize the per-control-cycle navigation log when a session has one."""
    if not path.is_file():
        return {"available": False, "reason": "navigation.jsonl not present"}, []
    rows = [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()
            if line.strip()]
    cte = []
    heading = []
    pose_age = []
    lookahead = []
    suggestions = []
    safety_angular = []
    navigation_commands = []
    ordered = sorted(rows, key=lambda row: float(row.get("host_monotonic_time_s") or 0.0))
    for row in ordered:
        tracking = row.get("controller_tracking") or {}
        if _finite_number(tracking.get("cross_track_error_signed_m")):
            cte.append(float(tracking["cross_track_error_signed_m"]))
        if _finite_number(tracking.get("heading_error_rad")):
            heading.append(math.degrees(float(tracking["heading_error_rad"])))
        if _finite_number(row.get("pose_source_age_s")):
            pose_age.append(float(row["pose_source_age_s"]))
        if _finite_number(tracking.get("lookahead_distance_m")):
            lookahead.append(float(tracking["lookahead_distance_m"]))
        suggestion = row.get("navigation_suggestion")
        if isinstance(suggestion, list) and len(suggestion) >= 2:
            suggestions.append(float(suggestion[1]))
        safety = row.get("safety_output")
        if isinstance(safety, list) and len(safety) >= 2:
            safety_angular.append(float(safety[1]))
        pose = row.get("pose_map")
        feedback = row.get("robot_feedback") or {}
        localization = row.get("robot_localization") or {}
        command = row.get("navigation_suggestion")
        navigation_commands.append({
            "host_wall_time_s": row.get("host_wall_time_s"),
            "host_monotonic_time_s": row.get("host_monotonic_time_s"),
            "pose_source_stamp_s": row.get("pose_source_stamp_s"),
            "pose_source_age_s": row.get("pose_source_age_s"),
            "pose_frame_id": row.get("pose_frame_id"),
            "odom_frame_id": localization.get("odom_frame"),
            "odom_child_frame_id": localization.get("odom_child_frame"),
            "odom_pose_xyz_m": localization.get("odom_pose_xyz_m"),
            "odom_pose_quat_xyzw": localization.get("odom_pose_quat_xyzw"),
            "odom_twist": localization.get("odom_twist"),
            "imu_samples_json": json.dumps(row.get("imu_samples") or {},
                                            separators=(",", ":"), sort_keys=True),
            "map_to_odom_xyz_m": localization.get("map_to_odom_xyz_m"),
            "map_to_odom_quat_xyzw": localization.get("map_to_odom_quat_xyzw"),
            "map_to_odom_lookup_stamp_s": localization.get("map_to_odom_lookup_stamp_s"),
            "pose_x_m": None if not pose else pose[0],
            "pose_y_m": None if not pose else pose[1],
            "pose_yaw_rad": None if not pose else pose[2],
            "cross_track_error_signed_m": tracking.get("cross_track_error_signed_m"),
            "path_tangent_heading_rad": tracking.get("path_tangent_heading_rad"),
            "remaining_path_projection_m": tracking.get("remaining_path_projection_m"),
            "remaining_path_segment_index": tracking.get("remaining_path_segment_index"),
            "desired_heading_rad": tracking.get("desired_heading_rad"),
            "heading_error_rad": tracking.get("heading_error_rad"),
            "lookahead_distance_m": tracking.get("lookahead_distance_m"),
            "lookahead_target_map_m": tracking.get("lookahead_target_map_m"),
            "controller_raw_vx_m_s": (tracking.get("controller_raw_command") or [None, None])[0],
            "controller_raw_wz_rad_s": (tracking.get("controller_raw_command") or [None, None])[1],
            "navigation_vx_m_s": None if not command else command[0],
            "navigation_wz_rad_s": None if not command else command[1],
            "safety_vx_m_s": (row.get("safety_output") or [None, None])[0],
            "safety_wz_rad_s": (row.get("safety_output") or [None, None])[1],
            "safety_source": row.get("safety_source"),
            "safety_zero_reason": row.get("safety_zero_reason"),
            "sdk_velocity_body": feedback.get("velocity_body"),
            "sdk_angular_raw": feedback.get("angular_raw"),
            "path_version": row.get("path_version"),
            "navigation_state": row.get("navigation_state"),
        })
    reversals = _sign_reversals(suggestions, deadband=0.005)
    duration = None
    if len(ordered) > 1:
        duration = (float(ordered[-1].get("host_monotonic_time_s", 0.0))
                    - float(ordered[0].get("host_monotonic_time_s", 0.0)))
    metrics = {
        "available": True,
        "sample_count": len(ordered),
        "duration_s": duration,
        "cross_track_rmse_m": _rmse(cte),
        "cross_track_max_abs_m": max((abs(value) for value in cte), default=None),
        "cross_track_sample_count": len(cte),
        "heading_error_rmse_deg": _rmse(heading),
        "heading_error_sample_count": len(heading),
        "pose_age_s": _distribution(pose_age),
        "lookahead_distance_m": _distribution(lookahead),
        "navigation_angular_sign_reversals": reversals,
        "angular_reversal_deadband_rad_s": 0.005,
        "safety_angular_sign_reversals": _sign_reversals(safety_angular, deadband=0.005),
        "imu_diagnostics": _imu_diagnostics(ordered),
        "physical_ground_truth_available": False,
        "safety_recomputed": False,
    }
    return metrics, navigation_commands


def _finite_number(value) -> bool:
    try:
        return math.isfinite(float(value))
    except (TypeError, ValueError, OverflowError):
        return False


def _rmse(values: list[float]) -> float | None:
    if not values:
        return None
    return math.sqrt(sum(value * value for value in values) / len(values))


def _distribution(values: list[float]) -> dict:
    if not values:
        return {"count": 0}
    ordered = sorted(values)
    p95_position = 0.95 * (len(ordered) - 1)
    p95_lower = int(math.floor(p95_position))
    p95_upper = int(math.ceil(p95_position))
    p95_fraction = p95_position - p95_lower
    p95 = (ordered[p95_lower] * (1.0 - p95_fraction)
           + ordered[p95_upper] * p95_fraction)
    return {"count": len(ordered), "min": ordered[0],
            "median": statistics.median(ordered), "p95": p95,
            "max": ordered[-1]}


def _imu_diagnostics(rows: list[dict]) -> dict:
    """Summarize unique source-stamped IMU samples from recorder rows."""
    by_topic = {}
    for row in rows:
        samples = row.get("imu_samples") or {}
        if not isinstance(samples, dict):
            continue
        for topic, sample in samples.items():
            if not isinstance(sample, dict):
                continue
            stamp = sample.get("stamp_s")
            angular = sample.get("angular_velocity_rad_s")
            orientation = sample.get("orientation_xyzw")
            if (sample.get("angular_velocity_valid") is False
                    or not _finite_number(stamp) or not isinstance(angular, list)
                    or len(angular) != 3 or not all(_finite_number(value) for value in angular)):
                continue
            entry = {"stamp_s": float(stamp),
                     "angular_z_rad_s": float(angular[2]),
                     "orientation_xyzw": orientation}
            by_topic.setdefault(str(topic), {})[entry["stamp_s"]] = entry
    result = {}
    for topic, unique in by_topic.items():
        samples = [unique[stamp] for stamp in sorted(unique)]
        times = [sample["stamp_s"] for sample in samples]
        gyro_z = [sample["angular_z_rad_s"] for sample in samples]
        intervals = [right - left for left, right in zip(times, times[1:])]
        integrated = 0.0
        integrated_intervals = 0
        yaws = []
        previous_yaw = None
        unwrapped_yaw = 0.0
        for index, sample in enumerate(samples):
            dt = intervals[index - 1] if index else 0.0
            if 0.0 < dt <= 0.5:
                integrated += 0.5 * (gyro_z[index - 1] + gyro_z[index]) * dt
                integrated_intervals += 1
            quaternion = sample.get("orientation_xyzw")
            if (sample.get("orientation_valid", True)
                    and isinstance(quaternion, list) and len(quaternion) == 4 and all(
                    _finite_number(value) for value in quaternion)):
                x, y, z, w = (float(value) for value in quaternion)
                yaw = math.atan2(2.0 * (w * z + x * y),
                                 1.0 - 2.0 * (y * y + z * z))
                if previous_yaw is None:
                    unwrapped_yaw = yaw
                else:
                    unwrapped_yaw += (yaw - previous_yaw + math.pi) % (2.0 * math.pi) - math.pi
                previous_yaw = yaw
                yaws.append(unwrapped_yaw)
        result[topic] = {
            "sample_count": len(samples),
            "source_duration_s": times[-1] - times[0] if len(times) > 1 else 0.0,
            "max_source_interval_s": max(intervals, default=0.0),
            "angular_z_mean_rad_s": statistics.mean(gyro_z) if gyro_z else None,
            "angular_z_std_rad_s": statistics.pstdev(gyro_z) if len(gyro_z) > 1 else 0.0,
            "integrated_angular_z_deg": math.degrees(integrated),
            "integrated_interval_count": integrated_intervals,
            "orientation_yaw_drift_deg": (math.degrees(yaws[-1] - yaws[0])
                                           if len(yaws) > 1 else None),
            "orientation_yaw_range_deg": (math.degrees(max(yaws) - min(yaws))
                                          if yaws else None),
        }
    return result


def _sign_reversals(values: list[float], deadband: float) -> int:
    signs = [1 if value > deadband else -1 if value < -deadband else 0
             for value in values]
    nonzero = [sign for sign in signs if sign]
    return sum(left != right for left, right in zip(nonzero, nonzero[1:]))


def session_suggestion(row, session_directory, controller, maps):
    """Restore the recorded decision inputs, returning explicit missing capabilities."""
    required = ("pose", "nav_goal", "nav_path", "map_reference")
    missing = [key for key in required if not row.get(key)]
    if missing:
        return None, "missing fields: " + ", ".join(missing)
    reference = row["map_reference"]
    relative = reference.get("path")
    if not relative:
        return None, "map_reference has no content path"
    root = session_directory.resolve()
    target = (root / relative).resolve()
    if not target.is_relative_to(root):
        return None, "map reference escapes session directory"
    if not target.is_file():
        return None, "referenced map snapshot is missing"
    if target not in maps:
        from host_ui.app.mapstore import load_map_file
        maps[target] = load_map_file(target)
    grid = maps[target]
    pose = row["pose"]
    goal = row["nav_goal"]
    goal = tuple(goal[:2]) + ((math.radians(goal[2]),) if len(goal) > 2 and goal[2] is not None else ())
    observation = NavigationDecisionObservation(
        row["ts"], "recorded_wall_time", str(root),
        pose_map=(pose[0], pose[1], math.radians(pose[2])),
        map_frame_id=row.get("pose_frame_id") or grid.name,
        pose_map_valid=row.get("pose_valid", True),
        map_grid=grid, map_version=reference.get("sha256"),
        map_resolution_m=grid.resolution,
        map_origin=(grid.origin[0], grid.origin[1], math.radians(grid.origin[2])),
        path=row["nav_path"], path_frame_id=row.get("nav_path_frame_id") or grid.name,
        path_version=row.get("nav_path_version"), goal=goal,
        metadata={"source": "recorded_host_session", "safety_recomputed": False})
    return controller.step(observation), "recorded map/path/goal; controller suggestion only; host safety is historical"


def replay(stationary_path: Path, map_path: Path, telemetry_path: Path,
           output: Path) -> dict:
    output.mkdir(parents=True, exist_ok=True)
    stationary = _diagnose_stationary(stationary_path)
    map_diagnosis = _diagnose_map(map_path)
    rows, metadata = _read_session(telemetry_path)
    navigation_trace_path = telemetry_path.with_name("navigation.jsonl")
    navigation_trace, navigation_command_rows = _diagnose_navigation_trace(
        navigation_trace_path)
    stationary_document = _json(stationary_path)
    grid, map_document = _load_saved_map(map_path)
    replay_goal = (float(map_document["pose"]["x"]) + 1.0,
                   float(map_document["pose"]["y"]))
    controller = PurePursuitController({"max_speed_m_s": 0.18,
                                      "max_yaw_rad_s": 0.6,
                                      "lookahead_m": 0.45})
    map_hash = _sha256(map_path)
    commands_path = output / "commands.csv"
    command_rows = []
    session_maps = {}
    session_controller = PurePursuitController({
        "max_speed_m_s": min((metadata.get("navigation_config") or {}).get("max_speed_m_s", .18),
                              (metadata.get("limits") or {}).get("max_forward_m_s", .3)),
        "max_yaw_rad_s": min((metadata.get("navigation_config") or {}).get("max_yaw_rad_s", .6),
                              (metadata.get("limits") or {}).get("max_yaw_rad_s", .8)),
        "goal_tolerance_m": (metadata.get("navigation_config") or {}).get("tolerance_m", .15),
        "yaw_tolerance_rad": math.radians((metadata.get("navigation_config") or {}).get("yaw_tolerance_deg", 15)),
        "lookahead_m": (metadata.get("navigation_config") or {}).get("lookahead_m", .45)})
    for row in sorted(rows, key=lambda item: float(item.get("ts") or 0)):
        recorded = row.get("command") or [None, None]
        suggestion_started = time.perf_counter()
        suggestion, capability = session_suggestion(row, telemetry_path.parent, session_controller, session_maps)
        suggestion_compute_ms = (time.perf_counter() - suggestion_started) * 1000.0
        suggested = (None if suggestion is None else
                     (suggestion.command.linear_x_m_s, suggestion.command.angular_z_rad_s))
        command_rows.append({
            "dataset": "host_session", "timestamp_s": row.get("ts"), "elapsed_s": row.get("t"),
            "controller": "recorded_host_command" if suggestion is None else "shared_pure_pursuit",
            "suggested_vx_m_s": "" if suggested is None else suggested[0],
            "suggested_wz_rad_s": "" if suggested is None else suggested[1], "recorded_vx_m_s": recorded[0],
            "recorded_wz_rad_s": recorded[1],
            "delta_vx_m_s": "" if suggested is None or recorded[0] is None else suggested[0] - recorded[0],
            "delta_wz_rad_s": "" if suggested is None or recorded[1] is None else suggested[1] - recorded[1],
            "status": row.get("nav") if suggestion is None else suggestion.status,
            "safety_reason": row.get("zero_reason"),
            "compute_time_ms": "" if suggestion is None else round(suggestion_compute_ms, 6),
            "pose_map": json.dumps(row.get("pose"), separators=(",", ":")),
            "capability": capability,
        })
    for sample in sorted(stationary_document["samples"], key=lambda item: float(item["time"])):
        pose_record = sample.get("localization") or {}
        if not pose_record.get("valid"):
            continue
        pose = (float(pose_record["x"]), float(pose_record["y"]),
                math.radians(float(pose_record["yaw_deg"])))
        started = time.perf_counter()
        plan = plan_path(grid, pose[:2], replay_goal, 0.30, False)
        observation = NavigationDecisionObservation(
            sample["time"], "recorded_wall_time", "stationary_fault_reconstruction",
            pose_map=pose, map_frame_id=pose_record.get("frame") or "map",
            pose_map_valid=True, map_grid=grid, map_version=map_hash,
            map_resolution_m=grid.resolution,
            map_origin=(grid.origin[0], grid.origin[1], math.radians(grid.origin[2])),
            map_content_sha256=map_hash, path=plan.path,
            path_frame_id=pose_record.get("frame") or "map", goal=replay_goal,
            lidar=None, depth=None,
            metadata={"reconstruction": True, "fixed_map": True})
        decision = controller.step(observation, plan.path)
        vx = wz = ""
        status = "path_rejected"
        reason = plan.reason
        if plan.ok and len(plan.path) >= 2:
            vx, wz = decision.command.linear_x_m_s, decision.command.angular_z_rad_s
            status = "suggestion_reconstructed"
            reason = "no synchronized scan; obstacle safety not evaluated"
        compute_ms = (time.perf_counter() - started) * 1000.0
        command_rows.append({
            "dataset": "stationary_fault_reconstruction", "timestamp_s": sample.get("time"),
            "elapsed_s": float(sample["time"]) - float(stationary_document["samples"][0]["time"]),
            "controller": "shared_pure_pursuit_fault_reconstruction",
            "suggested_vx_m_s": vx, "suggested_wz_rad_s": wz,
            "recorded_vx_m_s": "", "recorded_wz_rad_s": "",
            "delta_vx_m_s": "", "delta_wz_rad_s": "",
            "status": status, "safety_reason": reason,
            "compute_time_ms": round(compute_ms, 6),
            "pose_map": json.dumps(pose, separators=(",", ":")),
            "capability": "fixed saved map and explicit 1 m east reconstruction goal; no scan or time-synchronized map",
        })
    command_rows.sort(key=lambda row: float(row["timestamp_s"] or 0.0))
    fields = list(command_rows[0])
    with commands_path.open("w", encoding="utf-8-sig", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(command_rows)
    navigation_commands_path = output / "navigation_commands.csv"
    if navigation_command_rows:
        with navigation_commands_path.open("w", encoding="utf-8-sig", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=list(navigation_command_rows[0]))
            writer.writeheader()
            writer.writerows(navigation_command_rows)

    inputs = [stationary_path, map_path, telemetry_path]
    if navigation_trace_path.is_file():
        inputs.append(navigation_trace_path)
    time_ranges = {
        str(stationary_path.resolve()): [
            float(stationary_document["samples"][0]["time"]),
            float(stationary_document["samples"][-1]["time"])],
        str(telemetry_path.resolve()): [
            min(float(row["ts"]) for row in rows if row.get("ts") is not None),
            max(float(row["ts"]) for row in rows if row.get("ts") is not None)],
        str(map_path.resolve()): None,
    }
    manifest = {
        "schema": "lite2-navigation-dataset-manifest-v1",
        "datasets": [
            {"path": str(stationary_path.resolve()), "sha256": _sha256(stationary_path),
             "time_range_s": time_ranges[str(stationary_path.resolve())],
             "record_count": len(stationary_document["samples"]),
             "available_fields": sorted({key for sample in stationary_document["samples"]
                                          for key in sample}),
             "association": "independent stationary localization capture for drift replay"},
            {"path": str(map_path.resolve()), "sha256": _sha256(map_path),
             "time_range_s": None, "record_count": 1,
             "available_fields": sorted(map_document.keys()),
             "association": "saved map/start-pose diagnosis; not assumed synchronized to other files"},
            {"path": str(telemetry_path.resolve()), "sha256": _sha256(telemetry_path),
             "time_range_s": time_ranges[str(telemetry_path.resolve())],
             "record_count": len(rows),
             "available_fields": sorted({key for row in rows for key in row}),
             "association": "host session telemetry; see per-control-cycle navigation trace when present"},
        ],
    }
    if navigation_trace_path.is_file():
        manifest["datasets"].append({
            "path": str(navigation_trace_path.resolve()),
            "sha256": _sha256(navigation_trace_path),
            "time_range_s": ([
                min(float(row["host_monotonic_time_s"]) for row in navigation_command_rows
                    if row.get("host_monotonic_time_s") is not None),
                max(float(row["host_monotonic_time_s"]) for row in navigation_command_rows
                    if row.get("host_monotonic_time_s") is not None),
            ] if any(row.get("host_monotonic_time_s") is not None
                     for row in navigation_command_rows) else None),
            "record_count": len(navigation_command_rows),
            "available_fields": sorted({key for row in navigation_command_rows for key in row}),
            "association": "same host session; localization source clock and host clocks are explicitly distinguished",
        })
    manifest_path = output / "dataset_manifest.json"
    manifest_path.write_text(json.dumps(manifest, ensure_ascii=False, indent=2), encoding="utf-8")
    summary = {
        "schema": "lite2-navigation-real-replay-v1", "offline_only": True,
        "real_robot_validated": False, "transport_loaded": False,
        "datasets": [{"path": str(path.resolve()), "sha256": _sha256(path),
                      "bytes": path.stat().st_size} for path in inputs],
        "stationary_localization": stationary, "saved_map_diagnosis": map_diagnosis,
        "imu_diagnostics": _imu_diagnostics(rows),
        "navigation_trace": navigation_trace,
        "session": {"rows": len(rows), "metadata": metadata,
                    "control_rows": sum(row.get("command") is not None for row in rows),
                    "goal_and_path_available": any(row.get("nav_goal") and row.get("nav_path") for row in rows),
                    "sensor_observations_available": any(bool((row.get("sensor_observation") or {}).get("points_odom")) for row in rows),
                    "recomputed_suggestion_rows": sum(row["dataset"] == "host_session"
                        and row["controller"] == "shared_pure_pursuit" for row in command_rows)},
        "reconstructed_control": {
            "controller": "shared_pure_pursuit_fault_reconstruction",
            "goal_map_m": replay_goal, "map_is_fixed_across_stationary_samples": True,
            "max_speed_m_s": 0.18, "max_yaw_rad_s": 0.6,
            "valid_suggestions": sum(row["status"] == "suggestion_reconstructed"
                                      for row in command_rows),
            "rejected_plans": sum(row["status"] == "path_rejected"
                                   for row in command_rows),
        },
        "outputs": {"commands_csv": str(commands_path.resolve()),
                    "navigation_commands_csv": (str(navigation_commands_path.resolve())
                                                 if navigation_command_rows else None)},
        "dataset_manifest": str(manifest_path.resolve()),
    }
    (output / "summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
    report = ["# Navigation replay report", "", "## Data-derived findings", "",
              f"- Stationary samples: {stationary['sample_count']} over {stationary['duration_s']:.3f} s.",
              f"- Map-frame x range: {stationary['x_range_m']:.5f} m, y range: {stationary['y_range_m']:.5f} m, yaw range: {stationary['yaw_range_deg']:.3f}°.",
              f"- Nearest occupied cell in saved map: {map_diagnosis['nearest_occupied_distance_m']:.5f} m.",
              f"- Planning from saved pose with {map_diagnosis['inflation_m']:.2f} m inflation: {map_diagnosis['plan_reason']}.",
              f"- Session telemetry rows exported: {len(rows)}.", "", "## Evidence limits", "",
              ("- Per-control-cycle navigation rows: %d; CTE RMSE: %s m; heading-error RMSE: %s°; angular sign reversals: %s." % (
                  navigation_trace.get("sample_count", 0),
                  "unavailable" if navigation_trace.get("cross_track_rmse_m") is None else "%.5f" % navigation_trace["cross_track_rmse_m"],
                  "unavailable" if navigation_trace.get("heading_error_rmse_deg") is None else "%.4f" % navigation_trace["heading_error_rmse_deg"],
                  navigation_trace.get("navigation_angular_sign_reversals", "unavailable"))),
              "Telemetry commands are preserved as references. Separate Pure Pursuit suggestions are reconstructed from each stationary pose using one fixed saved map and an explicit goal 1 m east of the saved-map pose. The reconstruction does not represent the controller's original historical input stream.",
              "The stationary pose sequence and saved map snapshot are separate datasets. The map diagnosis uses only the snapshot pose and map. The stationary log currently reports onsite confirmation as " + str(stationary["onsite_confirmation"]) + ".",
              "No ROS bag was present in the inspected workspace. This replay reads local JSON/JSONL and has no robot transport or SDK dependency.", ""]
    report.extend(["## Input dataset manifest", "",
                   f"Dataset hashes, available fields, time ranges and record counts are recorded in `{manifest_path.name}`.", ""])
    report.extend(["## Capture contract", "",
                   "- Save the map content hash and frame, source timestamp and receive timestamp for each observation.",
                   "- `navigation.jsonl` records each controller tick, path geometry on version changes, path/heading errors, lookahead target, raw and post-preview command, SafetyCore output and SDK feedback.",
                   "- Localization source stamps, host receive monotonic time, map-to-odom age, and host wall time remain separate clock fields.",
                   "- Navigation replay metrics are relative estimator/controller metrics. They do not establish physical path error without ground truth.",
                   "- Preserve controller source, configuration, encoder and model hashes for each session.", ""])
    (output / "report.md").write_text("\n".join(report), encoding="utf-8")
    return summary


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--stationary", type=Path, default=ROOT / "docs/acceptance/stationary_localization_20261115.json")
    parser.add_argument("--map", type=Path, default=ROOT / "docs/acceptance/map_start_diagnosis_20261115.json")
    parser.add_argument("--telemetry", type=Path, default=ROOT / "host_ui/sessions/session_20261115_213206_312298/telemetry.jsonl")
    parser.add_argument("--out", type=Path, default=ROOT / "navigation_benchmark/results/real_data_replay")
    args = parser.parse_args()
    print(json.dumps(replay(args.stationary, args.map, args.telemetry, args.out), ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
