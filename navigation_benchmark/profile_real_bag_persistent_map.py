"""Profile read-only persistent voxel fusion from pose-paired raw-bag samples.

This is an offline compute-path replay only. The accumulated map is never used
to authorize motion because its free-space evidence is not time-decayed.
"""

import csv
import json
from pathlib import Path
import sys
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "lite2_sim"))
sys.path.insert(0, str(ROOT / "lite2_sim/controllers/sensor_capture"))

from navigation_core.spatial_guard import ObservedVoxelMap, body_rotation, njit


RESULTS = ROOT / "navigation_benchmark/results/p6_scan_feasibility"
RECORDING = ROOT / "navigation_benchmark/results/p5_real_calibration/recordings/20261116_204729"
PROFILE_SOURCE = "real_stationary_raw_bag_persistent_accumulation_diagnostic"


def main():
    if njit is None:
        raise RuntimeError("Numba is required for this persistent-map profile; Python fallback would not be a useful latency measurement")
    shadow = json.loads((RESULTS / "real_lidar_tf_revalidated_shadow.json").read_text(encoding="utf-8"))
    frames = [row for row in shadow["frames"]
              if row.get("pose_stamp_s") is not None and row.get("status") != "stale_pose_rejected"]
    frames.sort(key=lambda row: row["stamp_s"])
    if not frames:
        raise RuntimeError("no pose-paired LiDAR frames in raw-bag shadow")

    resolution = shadow["voxel_resolution_m"]
    voxel_map = ObservedVoxelMap(resolution, "odom", frames[0]["stamp_s"])
    records = []
    poses = []
    for row in frames:
        arrays = np.load(RECORDING / "extracted" / row["array_file"])
        xyz = np.asarray(arrays["xyz"], dtype=float)
        xyz = xyz[np.isfinite(xyz).all(axis=1)]
        pose = np.asarray(row["body_pose_xyzrpy"], dtype=float)
        rotation = body_rotation(pose)
        sensor_origin = np.asarray(row["sensor_origin_odom_m"], dtype=float)
        world_points = xyz @ rotation.T + sensor_origin
        started = time.perf_counter()
        voxel_map.integrate_rays(sensor_origin, world_points, max_range_m=shadow["max_ray_range_m"])
        elapsed_ms = (time.perf_counter() - started) * 1000.0
        voxel_map.timestamp_s = row["stamp_s"]
        poses.append(pose[:3].copy())
        records.append(dict(array_file=row["array_file"], stamp_s=row["stamp_s"],
                            points=len(world_points), fusion_ms=elapsed_ms,
                            occupied_voxels=len(voxel_map.occupied),
                            free_voxels=len(voxel_map.free),
                            support_voxels=len(voxel_map.support),
                            dense_state_bytes=(0 if voxel_map._dense_state is None
                                               else int(voxel_map._dense_state.nbytes)),
                            dense_state=voxel_map._dense_state is not None,
                            pose_age_ms=row["pose_age_ms"],
                            synchronized_pose_available=True,
                            command_output_enabled=False))

    times = np.asarray([row["fusion_ms"] for row in records], dtype=float)
    warm_times = times[1:] if len(times) > 1 else times
    xyz_poses = np.asarray(poses, dtype=float)
    def latency_stats(values):
        return dict(n=len(values), mean=float(np.mean(values)),
                    p50=float(np.percentile(values, 50)), p95=float(np.percentile(values, 95)),
                    p99=float(np.percentile(values, 99)), max=float(np.max(values)))
    summary = dict(
        source_bag=str(RECORDING / "passive.bag"),
        source_sync_audit="real_lidar_tf_revalidated_shadow.json",
        source_sample_rate_hz=1.0,
        source_frames=len(shadow["frames"]),
        pose_paired_frames=len(frames),
        rejected_pose_frames=len(shadow["frames"]) - len(frames),
        pairing_threshold_ms=shadow["pose_match_limit_ms"],
        pairing_threshold_is_diagnostic_only=True,
        map_frame="odom",
        map_resolution_m=resolution,
        max_ray_range_m=shadow["max_ray_range_m"],
        point_downsampling=False,
        support_classifier_used=False,
        map_lifecycle="one accumulated map across the pose-paired 1Hz sample sequence",
        accumulated_map_used_for_motion_authorization=False,
        accumulated_free_space_time_decay=False,
        safety_note="Profiling only: stale free-space evidence is not used by any guard or command path.",
        body_position_span_m=float(np.linalg.norm(xyz_poses[-1] - xyz_poses[0])),
        fusion_ms=latency_stats(times),
        warm_fusion_ms_excluding_first_update=latency_stats(warm_times),
        final_voxel_counts=dict(occupied=len(voxel_map.occupied), free=len(voxel_map.free),
                                support=len(voxel_map.support)),
        dense_state_bytes=int(voxel_map._dense_state.nbytes) if voxel_map._dense_state is not None else 0,
        max_dense_state_bytes=max((row["dense_state_bytes"] for row in records), default=0),
        numba_dense_state=voxel_map._dense_state is not None,
        dense_state_preserved_frames=sum(bool(row["dense_state"]) for row in records),
        sparse_fallback_frames=sum(not bool(row["dense_state"]) for row in records),
        pre_fix_sparse_fallback_baseline=dict(
            provenance="first run on the same raw-bag samples before the dense-growth fix; retained from console/profile observation",
            n=57, mean_ms=3751.096677192978, p50_ms=3892.358300000069,
            p95_ms=4319.315460000007, p99_ms=4465.977007999927,
            max_ms=4504.957599999898,
            final_dense_state_preserved=False),
        command_output_enabled=False,
        robot_motion_performed=False,
        frames=records,
    )
    json_path = RESULTS / "real_lidar_persistent_map_update_profile.json"
    json_path.write_text(json.dumps(summary, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")

    csv_path = RESULTS / "LATENCY_PROFILE.csv"
    with csv_path.open("r", encoding="utf-8-sig", newline="") as handle:
        reader = csv.DictReader(handle)
        fieldnames = reader.fieldnames
        existing = [row for row in reader if row.get("profile_source") != PROFILE_SOURCE]
    for row in records:
        existing.append(dict(frame="persistent_" + row["array_file"], points=row["points"],
                             fusion_ms=row["fusion_ms"], guard_ms="",
                             occupied_voxels=row["occupied_voxels"], free_voxels=row["free_voxels"],
                             guard_reason="", synchronized_pose_available="True",
                             planner_candidate_ms="", planner_motion_candidate="",
                             known_free_adapter_accept="", scan_map_rejection="",
                             profile_source=PROFILE_SOURCE, support_voxels=row["support_voxels"]))
    with csv_path.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=fieldnames, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(existing)
    print(json.dumps({"frames": len(frames), "fusion_ms": summary["fusion_ms"],
                      "body_position_span_m": summary["body_position_span_m"],
                      "final_voxel_counts": summary["final_voxel_counts"],
                      "profile": str(json_path)}, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
