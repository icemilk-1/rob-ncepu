# P5-MAP-01 map pipeline audit

**Scope:** source inspection plus read-only P5 snapshots already recorded on 2026-11-16. No robot commands were issued for this audit. The dynamic overlay implementation in this candidate remains disabled pending replay deployment and acceptance.

## Data path

1. The mapping launch reuses `/rslidar_points`. A static `base_link -> rslidar` transform is published at `(0.243, 0, 0.058)` m. FAST_VGICP scan matching odometry and hdl_graph_slam both consume the configured point topic. hdl_graph_slam optimizes a graph and publishes the `map -> odom` correction; it aggregates registered keyframe clouds at a 0.01 m map cloud resolution on a 3 s interval.
2. The hdl prefiltering nodelet consumes the same point topic with 0.4–100 m distance limits, 0.1 m voxel filtering and radius outlier removal. Its output is remapped to `/filtered_points`, which is the `octomap_server` input.
3. `octomap_server` uses map frame, 0.05 m voxels, 12 m sensor range, and inserts returns within z=0.15–1.5 m. Its 2-D projection covers z=0–1.5 m, is latched and currently uses incremental projection.
4. `ssh_ros_stream.py` subscribes to `/projected_map`; the Host stores that grid as `self.map`. Host `PointNavigator` A* and Frontier receive this same grid. The shared Frontier and baseline planner use the configured inflation radius and reject unknown cells. There is no independently consumed local obstacle costmap in the current exploration path.

## Clearing, lifetime and projection

`octomap_server` performs inverse sensor model updates, including free-ray updates before each finite return. The current launch sets hit/miss/min/max probabilities to 0.7/0.2/0.12/0.85. This is evidence that free rays are enabled, not proof that every expected ray is valid or reaches the voxel. Cells behind the current return are occluded by construction. Cells outside the sensor range or without valid TF receive no clearing evidence.

The octree is the only world obstacle layer in this chain. The launch does not configure separate static and dynamic layers, semantic persistence, observation age, or a clear-evidence threshold. OctoMap's bounded log odds can clear a previously saturated voxel after enough valid misses; the old `dynamic_occupancy_replay.py` only modeled a scalar voxel and is not a 3-D ray/projection validation. The latched 2-D grid is an output view, not a second independently aging map. Incremental projection can lag or retain stale projected content if the implementation does not revisit the changed column; no old/new 3-D-to-2-D cell pair was captured to prove this happened in the incident.

## What the captured evidence establishes

- The read-only start snapshot showed a raw-free start cell, but occupied projected cells at about 0.20–0.24 m from the pose. Both the historical 0.30 m and current 0.45 m Euclidean inflation masks reject that start. No dynamic/static provenance was attached to those cells.
- The captured `/projected_map` was about 2.22 s old at receipt in the start-rejection record. Its origin quaternion was `[0,0,0,0]`, which is invalid. Existing host reconstruction used a yaw formula that returns zero for this value; that is not a validated map orientation. The separate later sensor snapshot likewise recorded a zero origin quaternion. Do not classify these cells as walls or self returns from this snapshot alone.
- A raw cloud and filtered cloud were paired in another read-only record. The lower-height near-body returns and the transform alignment check do not establish a physical self-reflection: no synchronized robot envelope / object measurement was taken, and the optional CropBox self-filter was disabled.
- The Host map callback uses the `OccupancyGrid` that it receives; map version/cache handling exists, and significant corrections can cancel a path. The candidate map identity tests show path consumers rebuild from new map data. The old record does not prove that a particular live A* call consumed a post-clear map revision.
- hdl_graph_slam graph optimization can move registered keyframes and map geometry. The captured artifacts do not quantify a loop-closure displacement or prove that it caused the historical obstacle. Pose correction remains a plausible source of double edges/ghosting that needs bag-level before/after cell correlation.

## 0.30 m versus 0.45 m

0.30 m is the historical P3.1 diagnostic radius used in the earlier start-refusal investigation; it is not a current runtime OctoMap setting. The live Host config and recorded status use 0.45 m for both navigation and shared Frontier. The 0.15 m difference is a more conservative footprint/pose-error margin: the configured 0.60 x 0.44 m body has a 0.372 m corner radius. With nearby occupied cells only 0.20–0.24 m away, both radii reject the measured start, so changing from 0.45 to 0.30 would not restore it and would reduce the existing safety margin.

## Finding

There is no evidence for one uniquely proven fault such as “OctoMap never ray-clears.” The deterministic system-level cause of the behavior is that the planner receives a single persistent projected OctoMap, with no static/dynamic provenance or bounded local clear override; the captured old obstacle cells were still occupied in that planner input. The exact upstream reason those cells remained occupied (insufficient valid misses, incremental 2-D projection lag, stale map/TF, or SLAM registration correction) is **not determined** by available recordings. The invalid map origin quaternion and stale source stamp are confirmed data-integrity defects in the recorded start snapshot and independently prevent a trustworthy physical classification.

The new `DynamicObstacleLayer` is a conservative candidate overlay with timestamp gating and ray-endpoint occlusion. It does not modify OctoMap's static data and is not enabled by the current launch/deployment. Until its ROS adapter is installed, replayed against timestamped clouds, and selected as the Host map topic, it is not the active planner map and cannot be credited with fixing a live robot.
