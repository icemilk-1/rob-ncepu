# Navigation Replay & Benchmark

Final acceptance evidence: [ACCEPTANCE.md](../docs/subsystems/benchmark/ACCEPTANCE.md). Final baseline ledger: `results/unified_controller_course`; complete two-fault ledger: `results/unified_fault_matrix`. Both provide `runs.json`, `summary.json`, `metrics.csv`, and `report.md`. `results/matrix_audit.json` checks all 27 required cases.

## Directory Layout

- `acceptance/`: 离线验收、几何核验、赛道回放与真机数据回放（`replay_real_data.py`、`audit_matrix.py`、`p3_1_*`、`race_*`、`replay_multimodal.py`）
- `p5_real_bag/`: P5 真机录包采集、动态建图回放、定位/IMU 诊断与阴影对比（`p5_*`）
- `p6_onboard/`: P6 机载影子部署、核心一致性与运行时冻结脚本（`p6_*`）
- `scan_mujoco/`: 扫描时序探针、CUDA 射线剖析与依赖外部 MuJoCo 环境的静态几何脚本（`scan_*`、`audit_flat_observation_coverage.py`、`profile_cuda_ray_fusion.py`）
- `results/`: 冻结验收账本与证据快照

## Real-data replay

The default run reads the checked-in stationary-localization sample, saved map diagnosis, and an upper-computer telemetry session. It is offline and has no robot transport or SDK imports.

```powershell
python navigation_benchmark/acceptance/replay_real_data.py
```

The output directory contains `commands.csv`, `summary.json`, and `report.md`. Historical telemetry does not contain synchronized maps, paths, or raw sensor observations, so the CSV preserves recorded commands and does not invent replacement controller decisions.

## MuJoCo course comparison（已外迁）

MuJoCo 仿真器、`benchmark_mujoco.py`、`.venv-mujoco` 和运行产物都在 [F:/airace_projects/simulation](F:/airace_projects/simulation/README.md)；本仓库没有 `benchmark_mujoco.py`。

`scan_mujoco/` 中仍有两个直接 `import mujoco` 的脚本，需要外部仿真工作区的 MuJoCo 环境：

- `scan_mujoco/scan_race_benchmark.py`：官方场地静态几何与射线基准。
- `scan_mujoco/audit_flat_observation_coverage.py`：平地观测覆盖审计。
