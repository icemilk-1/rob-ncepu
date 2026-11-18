# P5 dynamic mapping regression report

## Changes under test

- Added a disabled-by-default temporal ray overlay candidate in `lite2_sim/hardware/dynamic_obstacle_layer.py`, a ROS1 adapter, and an installable catkin package in `lite2_sim/ros1_dynamic_mapping`.
- Added a shared Frontier `waiting_for_map_clearance` state. It holds zero navigation output, waits for a map revision, limits a recovery episode to five attempts, then reruns the existing full inflated start check. It never clears the start cell, snaps the start, changes inflation, or treats unknown as free.
- The current launch defaults to `/projected_map`; no robot deployment or map-topic switch occurred.

## Executed checks

| Check | Result |
|---|---|
| Host navigation/map/Frontier, P3.1 geometry/diagnostics, shared-core, dynamic layer, deployment source and mapping runtime targeted batch | 154 passed (3.45 s) |
| Dynamic layer unit replay and explicit start diagnosis provenance/freshness codes | included in 136 passing tests |
| Blocked-start hold-zero, new-revision recovery and bounded five-attempt cap | included in 136 passing tests |
| MuJoCo baseline geometry/LiDAR regression | 7 passed in the locked `.venv-mujoco` environment |
| Current source replay of the stored P5 MuJoCo run | 325 frames; 43 command mismatches; status/result remained `timeout`; not a pass |
| Broad MuJoCo `run_tests.py` under system Python | not valid: missing `trimesh` and a shadowed `mujoco` import; do not count as a product regression failure |

The host integration asserts that ordinary navigation still enters through the existing `PointNavigator` and `SafetyCore`. It covers map-revision recovery and the five-attempt cap. The P5 replay mismatches are recorded rather than hidden; that stored run is a prior navigation session, and its observations do not exercise the new ROS dynamic layer. The new raster PNGs are deterministic synthetic cell-ray replay output, not a robot run.

## Baseline and compatibility

The existing `/projected_map` path, 0.45 m live inflation, unknown-cell rejection, A*, Pure Pursuit and SafetyCore execution gate remain the default. The new map node is not auto-started, so enabling it requires explicit deployment and topic selection. Historical P0–P3.1 result files were inspected, but a complete frozen-baseline P0–P3.1 suite was not rerun in this turn. The existing regression tests cover representative planner parity, map identity and SafetyCore behavior; they do not establish a whole-program historical golden match.

## Not validated

- ROS1 wrapper runtime against a live ROS master, TF buffer, 16-line LiDAR or OctoMap server.
- 3-D ray/2-D projection alignment through hdl_graph_slam loop closure.
- ROS bag playback of person-present/person-absent scans through the deployed mapping graph.
- Host consuming `/p5_dynamic_map`, measured A* refresh latency, or frontier stability during live map revisions.
- Any physical start clearance, human obstacle clearance, wall retention, or autonomous motion.
