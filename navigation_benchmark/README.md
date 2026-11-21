# Navigation Replay & Benchmark

Final acceptance evidence: [ACCEPTANCE.md](../docs/subsystems/benchmark/ACCEPTANCE.md). Final baseline ledger: `results/unified_controller_course`; complete two-fault ledger: `results/unified_fault_matrix`. Both provide `runs.json`, `summary.json`, `metrics.csv`, and `report.md`. `results/matrix_audit.json` checks all 27 required cases.

## Real-data replay

The default run reads the checked-in stationary-localization sample, saved map diagnosis, and an upper-computer telemetry session. It is offline and has no robot transport or SDK imports.

```powershell
python navigation_benchmark/replay_real_data.py
```

The output directory contains `commands.csv`, `summary.json`, and `report.md`. Historical telemetry does not contain synchronized maps, paths, or raw sensor observations, so the CSV preserves recorded commands and does not invent replacement controller decisions.

## MuJoCo course comparison

MuJoCo commands in this document now run from [F:/airace_projects/simulation](F:/airace_projects/simulation/README.md). Historical reference-course assets are in `F:\airace`.

Use the MuJoCo virtual environment to compare Pure Pursuit and local velocity sampling over the reference course and fixed seeds 42, 43, and 45.

```powershell
lite2_sim/.venv-mujoco/Scripts/python.exe navigation_benchmark/benchmark_mujoco.py
```

Add an existing 2997-input PPO model to include the learned controller.

```powershell
lite2_sim/.venv-mujoco/Scripts/python.exe navigation_benchmark/benchmark_mujoco.py --ppo-model lite2_sim/runs/rl_20261113/tracking_refined_45/policy.zip
```

Run either deterministic input fault against the same seed set.

```powershell
lite2_sim/.venv-mujoco/Scripts/python.exe navigation_benchmark/benchmark_mujoco.py --fault localization_drift --seeds 42
lite2_sim/.venv-mujoco/Scripts/python.exe navigation_benchmark/benchmark_mujoco.py --fault body_occupancy --seeds 42
```

Each result retains the native run directory and per-stage course evidence. Summary metrics include course success, traveled distance, elapsed simulation time, collision stops, manual interventions, sampled clearance using MuJoCo geometry distance, navigation-tick compute time, and wall time. Final refreshed clearance covers the executor envelope against every group-3 collision geometry using truth poses and recorded stage height settings, sampled at approximately 400 poses. Per-run clearance_scope states the exact scope; older fallback results cover rubble only. The MuJoCo truth evaluator remains separate from injected localization and occupancy inputs. Physical Lite2 validation is not implied.

`--refresh-existing --out <directory>` enriches an existing `runs.json` with native summary fields and recomputes clearance from its saved scene and truth trajectory when the original run predates clearance logging.

The real-data replay also writes `dataset_manifest.json` with hashes, available fields, record counts, time ranges where known, and the evidence linking each file. Missing synchronization and sensor fields remain explicit.

To run the complete fault matrix across the three controllers and seeds 42/43/45:

```powershell
lite2_sim/.venv-mujoco/Scripts/python.exe navigation_benchmark/benchmark_mujoco.py --seeds 42 43 45 --ppo-model lite2_sim/runs/rl_20261113/tracking_refined_45/policy.zip --faults body_occupancy localization_drift --out navigation_benchmark/results/unified_fault_matrix
```

Each fault receives a separate child directory. The parent ledger combines every completed run and retains fault labels on failure records. Both faults use the complete seven-stage course unless `--course-stage` explicitly narrows the run.
