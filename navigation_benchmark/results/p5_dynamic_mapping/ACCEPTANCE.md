# P5-MAP-01 acceptance

**Status: partial software candidate; dynamic mapping and real-robot acceptance are not complete.** The legacy map/planner remains the default. This candidate must not be used for autonomous motion until ROS deployment and site acceptance below are complete.

## Required answers

1. **Why did an obstacle remain after a person left?** The planner consumed a single projected OctoMap with no static/dynamic provenance or local clear override. The recorded projected cells remained occupied. The capture does not establish whether the upstream cause was missing valid free-ray evidence, an incremental 2-D projection issue, stale map/TF data, or SLAM registration correction; no uniquely determined sensor-side cause is claimed.
2. **OctoMap, projection, cache, or timestamps?** The deterministic system-level issue is the one-layer map contract. In the recorded start case there is also a confirmed 2.225 s source age at receipt and an invalid zero origin quaternion. Neither proves the historical moving-obstacle cause. A* reads Host's current `GridMap` from `/projected_map`; map-cache/revision handling exists, but no per-cell before/after scan evidence proves cache retention. Projection and timestamp defects remain live suspects.
3. **When will the candidate clear a temporary obstacle?** Only after at least 3 consecutive accepted clouds whose acquisition stamps pass the 0.5 s freshness gate, map-frame TF exists at each cloud timestamp, and a valid ray traverses the old occupied cell without a closer return. Free evidence must arrive within the 0.5 s observation window. The ray stops at its current hit. Out-of-range, invalid, stale, unknown, and occluded cells do not produce free evidence.
4. **Are real walls retained?** The synthetic replay retained a fixed occupied wall at 100 after three clears at the transient cell. This is software evidence only. A real wall will be protected when valid rays terminate on its returns; physical retention has not been tested.
5. **Can a blocked start recover automatically?** Shared Frontier now enters `waiting_for_map_clearance`, cancels navigation, holds zero output, and retries at most five times in one recovery episode, even across frequent map revisions. It resumes only after a new map and a complete check with the unchanged 0.45 m radius. After the budget is exhausted it remains stopped until the operator continues or intervenes. A true/unknown blocker stays blocked. This host behavior passed synthetic integration tests; ROS live recovery is not yet validated.
6. **Did map updates create A*/Frontier oscillation?** No oscillation was observed in the deterministic start recovery test. It does not test repeated noisy ROS maps, path significance thresholds or a live moving Frontier scene. Hysteresis stays in the existing shared Frontier core; a live oscillation acceptance is pending.
7. **Did the obstacle disappear on the real robot?** No. No dynamic layer was deployed or selected; the currently recorded real robot evidence is read-only and predates this candidate.
8. **Did SafetyCore or navigation safety semantics change?** The new waiting state routes future goals through the existing PointNavigator/SafetyCore and produces no recovery velocity. No inflation reduction, unknown-space permission, start clearing, start relocation or self-reflection filter was added. SafetyCore itself was not changed.

## Scenario matrix

| Scenario | Evidence/status |
|---|---|
| Person passes and leaves | Synthetic layer test clears after 3 valid free rays; ROS/robot pending |
| Person remains in path | Current endpoint is re-marked occupied; unit test covers hit precedence; robot pending |
| Person leaves behind another occluder | Endpoint-terminated ray preserves cells behind it; unit test passes |
| Fixed wall remains | Synthetic grid retains wall; physical test pending |
| Temporary start obstacle removed | Host test rechecks on a new map revision and replans; ROS pending |
| Real start obstacle remains | Full inflated mask rejects it; host test holds zero; physical test pending |
| Start overlaps unknown | Unknown stays blocked; layer test does not promote unknown to free |
| Body reflection | No self filter is enabled; measured body geometry/cause unconfirmed |
| Stale TF/cloud | Stale cloud rejected in unit test; ROS exact-time TF failure skips update; live test pending |
| Goal/map changes | Existing goal hysteresis preserved; live bounded-retry/oscillation run pending |

## Deployment gate

Before any motion test, install the `lite2_dynamic_mapping` catkin package and use `navigation_mapping.launch enable_dynamic_map_layer:=true`, then run a read-only bag/replay with synchronized raw cloud, exact-time TF, `/projected_map`, `/octomap_binary` or occupied leaf markers, and candidate output. Verify wall cells, person cells, unknown cells and map revision used by A*. Then have the on-site operator review all safety checks and explicitly approve a low-speed exploration test. No approval or deployment is recorded here, so no movement test has been run.
