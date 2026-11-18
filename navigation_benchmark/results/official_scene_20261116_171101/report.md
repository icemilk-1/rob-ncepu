# Navigation benchmark report

Scope: MuJoCo simulation; execution parameters remain uncalibrated on physical Lite2.

| Controller | Runs | Successes | Success rate | Collision rate |
|---|---:|---:|---:|---:|
| local_sampling | 3 | 3 | 1.000 | 0.000 |
| pure_pursuit | 3 | 3 | 1.000 | 0.000 |

## Run outcomes

| Controller | Seed | Fault | Outcome |
|---|---:|---|---|
| pure_pursuit | 42 | none | passed |
| pure_pursuit | 43 | none | passed |
| pure_pursuit | 45 | none | passed |
| local_sampling | 42 | none | passed |
| local_sampling | 43 | none | passed |
| local_sampling | 45 | none | passed |

## Measurement limits

Missing values remain blank in metrics.csv and null in runs.json.
Collision rate is the fraction of measured runs with at least one executor collision stop.
Clearance scope is retained per run as clearance_scope. Where scene_clearance.json is complete, distances cover the executor body envelope against all group-3 collision geometries using truth poses and recorded stage height settings. Older fallback measurements cover rubble only.
Compute times measure the navigation tick (including planning when scheduled); wall times also include sensor simulation and artifact generation.
Safety counts are intervention ticks, separate from manual intervention and collision stops.
Pending measurements: none

Native evidence paths, configuration and source hashes are retained in runs.json.
