# Navigation Replay & Benchmark

Final acceptance evidence: [ACCEPTANCE.md](../docs/subsystems/benchmark/ACCEPTANCE.md). Final baseline ledger: `results/unified_controller_course`; complete two-fault ledger: `results/unified_fault_matrix`. Both provide `runs.json`, `summary.json`, `metrics.csv`, and `report.md`. `results/matrix_audit.json` checks all 27 required cases.

## Real-data replay

The default run reads the checked-in stationary-localization sample, saved map diagnosis, and an upper-computer telemetry session. It is offline and has no robot transport or SDK imports.

```powershell
python navigation_benchmark/replay_real_data.py
```

The output directory contains `commands.csv`, `summary.json`, and `report.md`. Historical telemetry does not contain synchronized maps, paths, or raw sensor observations, so the CSV preserves recorded commands and does not invent replacement controller decisions.

## MuJoCo course comparison（已外迁）

MuJoCo 仿真器、`benchmark_mujoco.py`、`.venv-mujoco` 和运行产物都在 [F:/airace_projects/simulation](F:/airace_projects/simulation/README.md)；本仓库没有 `benchmark_mujoco.py`。历史课程对比与故障矩阵的中文命令在该工作区执行。

本目录仍有两个直接 `import mujoco` 的脚本，需要外部仿真工作区的 MuJoCo 环境：

- `scan_race_benchmark.py`：官方场地静态几何与射线基准。
- `audit_flat_observation_coverage.py`：平地观测覆盖审计。

其余 `p5_*`/`p6_*`、`replay_real_data.py` 是录包回放、机载部署与验收脚本，不依赖 MuJoCo；其中 `p5_connection.py`、`replay_real_data.py`、`audit_matrix.py`、`p3_1_geometry.py`、`p5_analyze.py` 被 `host_ui` 或其测试引用，不能整包外迁。
