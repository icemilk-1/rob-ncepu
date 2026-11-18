"""Replay a recorded SCAN candidate through its guarded MuJoCo tracker."""

import json
import argparse
import time
from pathlib import Path
import sys

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "lite2_sim"))
sys.path.insert(0, str(ROOT / "lite2_sim/controllers/sensor_capture"))
from mujoco_navigation import MujocoVelocityExecutor
from navigation_core.contracts import NavigationDecisionObservation
from navigation_core.scan_adapter import ScanPlannerAdapter, sample_bspline
from navigation_core.spatial_guard import BodyEnvelope, ObservedVoxelMap, SpatialGuard


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--live', action='store_true')
    args = parser.parse_args()
    results = ROOT / "navigation_benchmark/results/p6_scan_feasibility"
    run = ROOT / "lite2_sim/runs/mujoco_20261117_101624_ed25ef"
    config = json.loads((run / "config_snapshot.json").read_text())
    race = json.loads((ROOT / "lite2_sim/config/scan_race.json").read_text())
    model = mujoco.MjModel.from_xml_path(str(run / "scene.xml"))
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, 0)
    mujoco.mj_forward(model, data)
    executor = MujocoVelocityExecutor(model, data, config)
    body = race["body_envelope"]
    envelope = BodyEnvelope(body["lower_m"], body["upper_m"], body["margin_m"], body["provenance"])
    # Oracle map isolates tracking/time-gate behavior on the official flat
    # geometry. Each voxel in this bounded region is checked independently.
    resolution = .05
    probe = model.geom("navigation_envelope").id
    original_size = model.geom_size[probe].copy()
    model.geom_size[probe] = resolution/2
    environment = np.flatnonzero((model.geom_group == 3) & ((model.geom_contype != 0) | (model.geom_conaffinity != 0)))
    free, support, occupied = [], [], []
    for x in range(10, 43):
        for y in range(10, 31):
            for z in range(-1, 17):
                cell = (x, y, z)
                center = (np.asarray(cell)+.5)*resolution
                data.geom_xpos[probe] = center
                data.geom_xmat[probe] = np.eye(3).ravel()
                distances = np.linalg.norm(data.geom_xpos[environment]-center, axis=1)
                nearby = environment[distances <= model.geom_rbound[environment]+.1]
                hits = [model.geom(int(index)).name for index in nearby
                        if mujoco.mj_geomDistance(model, data, probe, int(index), .1, None) <= 1e-9]
                if any(name != "official_0" for name in hits):
                    occupied.append(cell)
                elif hits:
                    support.append(cell)
                else:
                    free.append(cell)
    model.geom_size[probe] = original_size
    voxels = ObservedVoxelMap(resolution, "map", 0, occupied=occupied, free=free, support=support)
    # Use dense storage for this fixed oracle region. Unknown padding stays
    # zero, and all oracle labels are copied without changing their meaning.
    lower = np.array([10, 10, -1], dtype=np.int64)
    state = np.zeros((33, 21, 18), dtype=np.uint8)
    for cells, value in ((free, 1), (occupied, 2), (support, 3)):
        local = np.asarray(cells, dtype=np.int64).reshape(-1, 3)-lower
        if len(local):
            state[local[:, 0], local[:, 1], local[:, 2]] = value
    voxels._dense_lower_idx, voxels._dense_state = lower, state
    raw = json.loads((results / "open_flat_official_repeat/ros/upstream_results.json").read_text())[0]
    spline = next(row for row in raw["trajectories"] if row["kind"] == "motion_candidate")
    _, points = sample_bspline(spline["pos_pts"], spline["knots"], spline["order"])
    poses = [[*point, 0, 0, 0] for point in points]
    adapter = ScanPlannerAdapter(dict(max_speed_m_s=.15, goal_tolerance_m=.12), SpatialGuard(envelope))
    trace = []
    dt = .05
    latest_ids = set()
    sequence = time.time_ns()
    simulation_time = 1.
    def exchange(body_pose):
        nonlocal sequence, simulation_time
        sequence += 1
        simulation_time += dt
        temporary = results/('live_flat_request_%d.tmp' % sequence)
        temporary.write_text(json.dumps(dict(sequence=sequence, pose=body_pose, clock_s=simulation_time)))
        temporary.replace(results/('live_flat_request_%d.json' % sequence))
        deadline = time.monotonic()+30
        while time.monotonic() < deadline:
            response = results/('live_flat_response_%d.json' % sequence)
            if response.exists():
                try:
                    reply = json.loads(response.read_text())
                    if reply['sequence'] == sequence:
                        return reply
                except PermissionError:
                    pass
            time.sleep(.005)
        raise RuntimeError('private ROS file bridge response timeout')
    if args.live:
        for warmup_tick in range(160):
            reply = exchange([1.,1.,.33,0.,0.,0.])
            if reply['trajectory']:
                break
        else:
            raise RuntimeError('no live SCAN candidate after warmup')
    for tick in range(101):
        tick_started = time.perf_counter()
        now = tick*dt
        body_pose = [executor.pose[0], executor.pose[1], executor.ground+executor.base_height,
                     executor.roll, executor.pitch, executor.pose[2]]
        # Static oracle geometry stays available at each tick. The recorded
        # candidate receipt time remains zero throughout this replay.
        stamp = 0.
        if args.live:
            reply = exchange(body_pose)
            now = reply['now_s']
            current = reply['trajectory']
            latest_ids.add(current['traj_id'])
            _, points = sample_bspline(current['pos_pts'], current['knots'], current['order'])
            poses = [[*point, 0, 0, 0] for point in points]
            stamp = current['timestamp_s']
        voxels.timestamp_s = now
        observation = NavigationDecisionObservation(now, "simulation", "scan-flat-replay",
            pose_map=[*body_pose[:2], body_pose[5]], pose_map_timestamp_s=now,
            pose_map_valid=True, map_frame_id="map", map_version="oracle-static",
            path_version="flat-0", path_frame_id="map", goal=[1.5, 1.],
            metadata=dict(body_pose_xyzrpy=body_pose, spatial_map=voxels, support_valid=True,
                scan_trajectory=dict(session_id="scan-flat-replay", frame_id="map",
                    clock_id="simulation", map_version="oracle-static", path_version="flat-0",
                    timestamp_s=stamp, poses_xyzrpy=poses)))
        decision_started = time.perf_counter()
        decision = adapter.step(observation)
        decision_ms = (time.perf_counter()-decision_started)*1000
        executor.step(decision.command, now, dt)
        tick_ms = (time.perf_counter()-tick_started)*1000
        trace.append(dict(time_s=now, candidate_age_s=now-stamp, decision_ms=decision_ms,
                          host_tick_wall_ms=tick_ms,
                          pose=list(executor.pose), velocity=executor.velocity.tolist(),
                          command=[decision.command.linear_x_m_s, decision.command.angular_z_rad_s],
                          status=decision.status, reason=decision.reason, collisions=executor.collisions))
    if args.live:
        temporary = results/('live_flat_request_%d.tmp' % (sequence+1))
        temporary.write_text(json.dumps(dict(sequence=sequence+1, stop=True)))
        temporary.replace(results/('live_flat_request_%d.json' % (sequence+1)))
    output = dict(input_candidate_source=('private loopback ROS1 SCAN with MuJoCo feedback' if args.live else 'recorded SCAN candidate'),
                  candidate_ids_consumed=len(latest_ids) if args.live else 1, candidate_receipt_replay_time_s=0.,
                  trajectory_messages_received=reply.get('trajectory_message_count') if args.live else 1,
                  map_source="MuJoCo static geometry per-voxel oracle", map_voxels=dict(free=len(free), support=len(support), occupied=len(occupied)),
                  execution_model="MujocoVelocityExecutor mocap velocity response",
                  motion_command_ticks=sum(abs(row["command"][0]) > 0 for row in trace),
                  first_rejection=next((row for row in trace if row["status"] == "input_rejected"), None),
                  final_pose=list(executor.pose), goal=[1.5, 1.],
                  final_error_m=float(np.linalg.norm(np.asarray(executor.pose[:2])-[1.5, 1.])),
                  path_length_m=executor.distance_m, collision_count=executor.collisions,
                  stopped=bool(np.linalg.norm(executor.velocity) < 1e-6),
                  goal_reached=bool(np.linalg.norm(np.asarray(executor.pose[:2])-[1.5, 1.]) <= .12),
                  planner_live_replanning=args.live, live_trajectory_ids=sorted(latest_ids),
                  control_clock='ROS /clock advanced exactly 0.05s per MuJoCo tick' if args.live else 'simulation replay',
                  control_wall_clock_synchronized_to_physics=False,
                  control_simulation_clock_synchronized_to_physics=True,
                  hardware_motion_output_enabled=False, trace=trace)
    for name in ('decision_ms', 'host_tick_wall_ms'):
        times = np.array([row[name] for row in trace])
        output[name] = dict(mean=float(times.mean()), median=float(np.median(times)),
                            p95=float(np.percentile(times, 95)), p99=float(np.percentile(times, 99)),
                            max=float(times.max()))
    output['stale_candidate_rejected_ticks'] = sum(row['reason']=='stale_scan_trajectory' for row in trace)
    filename = 'scan_flat_live_closed_loop.json' if args.live else 'scan_flat_candidate_closed_loop_replay.json'
    (results / filename).write_text(json.dumps(output, indent=2)+"\n")
    print(json.dumps({k:v for k,v in output.items() if k != "trace"}, indent=2))


if __name__ == "__main__":
    main()
