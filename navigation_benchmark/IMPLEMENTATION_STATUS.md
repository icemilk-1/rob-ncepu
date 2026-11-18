# Navigation Replay & Benchmark implementation evidence

This file retains historical implementation notes. Final delivery evidence is in ACCEPTANCE.md and the unified result ledgers; statements below about running jobs and pending checks describe earlier development stages.

## Verified results

- Local JSON/JSONL replay loads the stationary capture, map diagnostic and host session from the current workspace. The replay manifest retains hashes, record counts, available fields and known time ranges.
- 157 samples span 31.810089588 s with map x range 0.129835457 m. Saved map evidence includes occupied cells at 0.047368748 m. The saved start cell itself is free; original 0.30 m inflation rejects planning.
- Reconstructed stationary replay uses an explicit eastward goal and one fixed map. All 157 plans are rejected. Historical session lacks synchronized path/map/sensor inputs, so replacement suggestions and command deltas remain unavailable there.
- Host and MuJoCo share lookahead and forward tracking velocity primitives. Host final heading alignment also uses the shared primitive.
- Full seven-stage, seeds 42/43/45: shared Pure Pursuit passes 2/3 (seed 43 fails final position tolerance); local sampling passes 3/3; saved PPO times out 3/3. See `results/mujoco_course/runs.json`. Earlier and updated source versions are recorded in native run snapshots.
- Seed 42 ramp fault smoke runs: body occupancy fails task completion, localization drift passes. Native truth trajectories and collision records are independent of injected inputs. See `results/fault_body_occupancy` and `results/fault_localization_drift`.
- Replay network isolation and deterministic decisions: tests deny network construction and imports of robot transports; compare two CSV runs excluding compute timing. Combined targeted suite passed 38 tests; subsequent shared-controller suite passed 8 tests.

## Remaining acceptance work

- Common `step(observation, path)` adapters for sampling and guarded PPO now run in the session pipeline. Boundary and core tests pass (23 tests). Sampling and saved PPO body-occupancy ramp smoke runs have recorded task failures and complete metrics. PPO metadata confirms encoder dimension 2997 and model hash. These blocked-start runs do not prove successful policy inference during navigation. Full-course matrix rerun with current adapters and counters has been started under `results/unified_controller_course`; completion must be checked against live process and result evidence.
- The complete fault matrix is running under `results/unified_fault_matrix`. Body occupancy has all nine controller/seed results: every run terminates `start_blocked`, with zero collision stops. Localization drift full-course runs remain in progress. Earlier ramp-only smoke runs are separate evidence.
- Rerun full matrix with final instrumentation: older runs lack navigation-tick timing and safety intervention counts. Null measurements must remain null.
- Host compatibility scenarios now compare velocity (absolute tolerance 1e-8), state and reason for straight tracking, large heading errors, near-goal slowing and final alignment. All 36 host navigation tests pass. This validates the extracted velocity/alignment laws, while existing geometry regressions cover lookahead and map changes.
- Audit sensor source timestamps and transforms end to end. Host callbacks currently expose receive times for scans; acquisition timestamps remain explicitly missing.
- Full collision-environment clearance can now be recomputed from native truth trace and recorded stage inputs, including the scalar body-height response and envelope settings. First full run has 8183 aligned trace/input frames and minimum sampled distance 0.03940205 m. Refresh all final results to this scope; retain rubble audit separately. Reports identify fallback scope explicitly.
- Finish full regression and requirement-by-requirement acceptance after these changes. Physical deployment and calibration remain outside this offline/simulation iteration.

New-session replay restores recorded map references, path and goal, converts host degrees to radians, and computes suggestions through the common controller interface. Historical host safety output remains a separate reference; the raw Pure Pursuit replay does not reconstruct host lifecycle/safety decisions. Old sessions missing these inputs continue to export explicit capability gaps. The actual map diagnostic distance is recomputed from grid cell centers rather than copied from the saved diagnostic summary.

## Safety count definition

`safety_intervention_ticks` counts control ticks where a guard replaces a moving suggestion with a stop or nonforward motion. It is distinct from manual interventions, collision stops, candidate rejection counts and contiguous intervention episodes. The runner now accumulates per-tick deltas from each active session so stage changes preserve the total. Full-matrix runtime acceptance remains pending.
