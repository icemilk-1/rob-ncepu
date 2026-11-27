"""Locate unobserved body-volume cells in the existing official flat fixture."""

import json
from pathlib import Path
import sys

import numpy as np
import mujoco

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "lite2_sim/controllers/sensor_capture"))
from navigation_core.spatial_guard import BodyEnvelope, ObservedVoxelMap, SpatialGuard, body_rotation


def main():
    output = ROOT / "navigation_benchmark/results/p6_scan_feasibility"
    fixture = output / "official_flat_support_filtered"
    case = json.loads((fixture / "inputs.json").read_text())["cases"][0]
    config = json.loads((ROOT / "lite2_sim/config/scan_race.json").read_text())
    rays = np.load(fixture / case["map_arrays"])
    resolution = config["voxel_resolution_m"]
    origin = np.asarray(case["sensor_position_world_m"])
    pose = np.asarray(case["body_pose_xyzrpy"])
    voxels = ObservedVoxelMap(resolution, "map", 0)
    voxels.integrate_rays(origin, rays["xyz_world_m"], max_range_m=5., support_mask=rays["support_mask"])
    body = config["body_envelope"]
    half = (np.asarray(body["upper_m"]) - body["lower_m"]) / 2
    center = pose[:3] + body_rotation(pose) @ ((np.asarray(body["upper_m"]) + body["lower_m"]) / 2)
    padded_half = half + body["margin_m"]
    lower = np.floor((center - padded_half) / resolution).astype(int)
    upper = np.floor((center + padded_half) / resolution).astype(int)
    indices = np.stack(np.meshgrid(*(np.arange(lo, hi+1) for lo, hi in zip(lower, upper)), indexing="ij"), axis=-1).reshape(-1, 3)
    points = (indices + .5) * resolution
    local = (points - center) @ body_rotation(pose)
    intersects = np.all(np.abs(local) <= padded_half + resolution*.5 + 1e-10, axis=1)
    indices, points, local = indices[intersects], points[intersects], local[intersects]
    states = np.zeros(len(indices), dtype=np.uint8)
    if voxels._dense_state is not None:
        dense_indices = indices - voxels._dense_lower_idx
        inside = np.all((dense_indices >= 0) & (dense_indices < np.asarray(voxels._dense_state.shape)), axis=1)
        selected = dense_indices[inside]
        states[inside] = voxels._dense_state[selected[:, 0], selected[:, 1], selected[:, 2]]
    else:
        for index, cell in enumerate(map(tuple, indices)):
            if cell in voxels.occupied:
                states[index] = 2
            elif cell in voxels.support:
                states[index] = 3
            elif cell in voxels.free:
                states[index] = 1
    unknown = states == 0
    inside_body = np.all(np.abs(local) <= half + resolution*.5 + 1e-10, axis=1)
    delta = points - origin
    elevation = np.degrees(np.arctan2(delta[:, 2], np.linalg.norm(delta[:, :2], axis=1)))
    outside_fov = np.abs(elevation) > 60
    # A full voxel outside the declared vertical cone cannot have been observed
    # by these beams. Center classification below is retained separately.
    xy_distance = np.linalg.norm(delta[:, :2], axis=1)
    xy_corner = np.sqrt(2)*resolution*.5
    fully_above = (delta[:, 2]-resolution*.5) > np.tan(np.pi/3)*(xy_distance+xy_corner)
    fully_below = (-delta[:, 2]-resolution*.5) > np.tan(np.pi/3)*(xy_distance+xy_corner)
    full_outside = fully_above | fully_below
    result = dict(fixture="official_flat_support_filtered", body_pose=pose.tolist(),
                  sensor_origin=origin.tolist(), resolution_m=resolution,
                  body_bounds_m=[body["lower_m"], body["upper_m"]], margin_m=body["margin_m"],
                  query_cells=len(states), state_counts={name:int(np.count_nonzero(states == value)) for value,name in enumerate(("unknown","free","occupied","support"))},
                  unknown_intersecting_uninflated_body=int(np.count_nonzero(unknown & inside_body)),
                  unknown_only_in_margin=int(np.count_nonzero(unknown & ~inside_body)),
                  unknown_center_outside_vertical_fov=int(np.count_nonzero(unknown & outside_fov)),
                  unknown_entire_cell_outside_vertical_fov=int(np.count_nonzero(unknown & full_outside)),
                  unknown_center_inside_vertical_fov=int(np.count_nonzero(unknown & ~outside_fov)),
                  no_return_rays_in_input=False,
                  support_source="MuJoCo flat floor geometry ID oracle",
                  motion_output_enabled=False)
    inputs = json.loads((fixture / "inputs.json").read_text())
    model = mujoco.MjModel.from_xml_path(inputs["scene_xml"])
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    elevations = np.linspace(-np.pi/3, np.pi/3, 32)
    azimuths = np.linspace(-np.pi, np.pi, 360, endpoint=False)
    directions = np.stack(np.broadcast_arrays(
        np.cos(elevations[:, None])*np.cos(azimuths),
        np.cos(elevations[:, None])*np.sin(azimuths),
        np.sin(elevations[:, None])*np.ones(360)), axis=-1).reshape(-1, 3)
    distances = np.empty(len(directions))
    geom_ids = np.empty(len(directions), dtype=np.int32)
    mujoco.mj_multiRay(model, data, origin, directions.ravel(),
                      np.array([0, 0, 0, 1, 0, 0], dtype=np.uint8), True, -1,
                      geom_ids, distances, None, len(directions), 8.)
    misses = distances < 0
    # Simulation establishes these complete rays are clear within the cutoff.
    # The range-truncated endpoint at 5m remains free in integrate_rays.
    voxels.integrate_rays(origin, origin + directions[misses]*8., max_range_m=5.)
    envelope = BodyEnvelope(body["lower_m"], body["upper_m"], body["margin_m"], body["provenance"])
    result["simulator_certified_miss_replay"] = dict(
        emitted_rays=len(directions), certified_no_hit_rays=int(np.count_nonzero(misses)),
        original_hit_points=len(rays["xyz_world_m"]),
        guard_after_miss_rays=SpatialGuard(envelope).check([pose], voxels, 0, "map", support_valid=True),
        miss_evidence_source="MuJoCo collision-ray query within 8m cutoff",
        hardware_no_return_validated=False)
    np.savez_compressed(output / "flat_unknown_body_cells.npz", indices=indices[unknown], centers_m=points[unknown], intersects_body=inside_body[unknown], center_outside_fov=outside_fov[unknown], entire_cell_outside_fov=full_outside[unknown])
    (output / "flat_observation_coverage_audit.json").write_text(json.dumps(result, indent=2)+"\n")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
