"""Offline CPU/CUDA ray-fusion comparison with exact voxel-state checks."""

import json
import math
import os
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
TOOLCHAIN = ROOT / "tmp/work/p6_cuda_toolchain/nvidia"
os.environ["CUDA_HOME"] = str(TOOLCHAIN / "cuda_nvcc")
os.environ["NUMBA_CUDA_DRIVER"] = r"C:\Windows\System32\nvcuda.dll"
DLL_HANDLES = []
for directory in (TOOLCHAIN / "cuda_nvcc/nvvm/bin", TOOLCHAIN / "cuda_runtime/bin"):
    if directory.exists():
        DLL_HANDLES.append(os.add_dll_directory(str(directory)))

import numpy as np
from numba import cuda, njit
from numba.cuda import libdevice

sys.path.insert(0, str(ROOT / "lite2_sim/controllers/sensor_capture"))
from navigation_core.spatial_guard import _integrate_rays_numba, body_rotation


@njit
def ray_sample_counts(origin, points, resolution):
    counts = np.empty(len(points), dtype=np.int64)
    for row in range(len(points)):
        dx = points[row, 0] - origin[0]
        dy = points[row, 1] - origin[1]
        dz = points[row, 2] - origin[2]
        counts[row] = max(1, int(math.ceil(math.sqrt(dx*dx + dy*dy + dz*dz)/(resolution*.4))))
    return counts


@cuda.jit(fastmath=False)
def integrate_cuda(origin, points, hit, counts, resolution, lower, state):
    row = cuda.grid(1)
    if row >= points.shape[0]:
        return
    dx = points[row, 0] - origin[0]
    dy = points[row, 1] - origin[1]
    dz = points[row, 2] - origin[2]
    count = counts[row]
    for sample in range(count + 1):
        fraction = libdevice.ddiv_rn(float(sample), float(count))
        ix = int(math.floor(libdevice.ddiv_rn(libdevice.dadd_rn(origin[0], libdevice.dmul_rn(dx, fraction)), resolution))) - lower[0]
        iy = int(math.floor(libdevice.ddiv_rn(libdevice.dadd_rn(origin[1], libdevice.dmul_rn(dy, fraction)), resolution))) - lower[1]
        iz = int(math.floor(libdevice.ddiv_rn(libdevice.dadd_rn(origin[2], libdevice.dmul_rn(dz, fraction)), resolution))) - lower[2]
        # Atomic max preserves occupied over free when rays share a voxel.
        value = 2 if sample == count and hit[row] else 1
        cuda.atomic.max(state, (ix, iy, iz), value)


def stats(values):
    values = np.asarray(values, dtype=float)
    return dict(n=len(values), mean=float(values.mean()), median=float(np.median(values)),
                p95=float(np.percentile(values, 95)), p99=float(np.percentile(values, 99)),
                max=float(values.max()))


def main():
    output = ROOT / "navigation_benchmark/results/p6_scan_feasibility"
    source = ROOT / "navigation_benchmark/results/p5_real_calibration/recordings/20261116_204729/extracted"
    shadow = json.loads((output / "real_lidar_tf_revalidated_shadow.json").read_text())
    rows = []
    for frame in shadow["frames"]:
        if frame.get("pose_stamp_s") is None:
            continue
        started = time.perf_counter()
        xyz = np.asarray(np.load(source / frame["array_file"])["xyz"], dtype=np.float64)
        xyz = xyz[np.isfinite(xyz).all(axis=1)]
        origin = np.asarray(frame["sensor_origin_odom_m"], dtype=np.float64)
        points = xyz @ body_rotation(frame["body_pose_xyzrpy"]).T + origin
        delta = points - origin
        length = np.linalg.norm(delta, axis=1)
        hit = length <= 5.
        points = np.ascontiguousarray(origin + delta * np.minimum(1., 5. / np.maximum(length, 1e-12))[:, None])
        lower = np.floor(np.minimum(points.min(axis=0), origin) / .05).astype(np.int64)
        upper = np.floor(np.maximum(points.max(axis=0), origin) / .05).astype(np.int64)
        shape = tuple(int(v) for v in upper - lower + 1)
        preparation_ms = (time.perf_counter() - started) * 1000
        started = time.perf_counter()
        cpu_state = np.zeros(shape, dtype=np.uint8)
        _integrate_rays_numba(origin, points, hit, np.zeros(len(points), dtype=np.bool_), .05, lower, cpu_state)
        cpu_ms = (time.perf_counter() - started) * 1000
        started = time.perf_counter()
        counts = ray_sample_counts(origin, points, .05)
        # int32 is required for the atomic occupancy update. Include allocation,
        # both transfers and synchronization in the GPU wall-time measurement.
        device_state = cuda.to_device(np.zeros(shape, dtype=np.int32))
        device_points = cuda.to_device(points)
        device_origin = cuda.to_device(origin)
        device_lower = cuda.to_device(lower)
        device_hit = cuda.to_device(hit)
        device_counts = cuda.to_device(counts)
        integrate_cuda[(len(points) + 127) // 128, 128](
            device_origin, device_points, device_hit, device_counts, .05, device_lower, device_state)
        gpu_state = device_state.copy_to_host()
        cuda.synchronize()
        gpu_ms = (time.perf_counter() - started) * 1000
        differences = int(np.count_nonzero(cpu_state != gpu_state))
        mismatch_counts = {}
        for cpu_value in range(3):
            for gpu_value in range(3):
                if cpu_value != gpu_value:
                    mismatch_counts[str(cpu_value) + "_to_" + str(gpu_value)] = int(np.count_nonzero(
                        (cpu_state == cpu_value) & (gpu_state == gpu_value)))
        rows.append(dict(frame=frame["array_file"], points=len(points), preparation_ms=preparation_ms,
                         cpu_fusion_ms=cpu_ms, gpu_fusion_with_transfers_ms=gpu_ms,
                         voxel_state_mismatches=differences, voxel_count=int(cpu_state.size),
                         mismatch_counts=mismatch_counts,
                         gpu_state_bytes=int(gpu_state.nbytes)))
        print(frame["array_file"], round(cpu_ms, 3), round(gpu_ms, 3), differences, flush=True)
    warm = rows[1:]
    result = dict(device=cuda.get_current_device().name.decode(),
                  input_frames=len(rows), resolution_m=.05, range_m=5.,
                  support_labels_present=False, motion_output_enabled=False,
                  cpu_state_dtype="uint8", gpu_state_dtype="int32",
                  cuda_fastmath=False, warmup_excluded_frames=1,
                  gpu_sample_count_source="CPU njit scalar arithmetic matching the reference kernel; included in GPU timing",
                  gpu_profile_scope="fresh per-frame map; allocation, CPU sample counts, host/device transfers, kernel and synchronization included",
                  cuda_toolchain="isolated NVIDIA pip CUDA 11.8.89 nvcc/runtime wheels under tmp/work/p6_cuda_toolchain",
                  driver_version="572.61",
                  cpu_warm_ms=stats([r["cpu_fusion_ms"] for r in warm]),
                  gpu_warm_with_transfers_ms=stats([r["gpu_fusion_with_transfers_ms"] for r in warm]),
                  voxel_state_mismatches=sum(r["voxel_state_mismatches"] for r in rows),
                  frames=rows)
    (output / "cuda_ray_fusion_profile.json").write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps({k:v for k,v in result.items() if k != "frames"}, indent=2))


if __name__ == "__main__":
    main()
