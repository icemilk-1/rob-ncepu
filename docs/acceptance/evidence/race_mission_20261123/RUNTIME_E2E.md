# RACE runtime 端到端与历史输入回放（2026-11-23）

## 等级

**OFFLINE-ONLY**。`lite2_sim.onboard` + `ShadowRosTransport` 测试替身，无 ROS、无机器人、无运动。真机仍需现场验收（NEEDS-HW）。

## 版本

| 文件 | sha256 | 说明 |
| --- | --- | --- |
| `lite2_sim/onboard/runtime.py` | `a342710af7db9a1f0c0cf11c441a42abad7300ec2c0ec244641a8a235202e490` | RACE 接线 |
| `lite2_sim/tests/test_race_runtime_wiring.py` | `9c9e65fa4c35836405c7ac910f70cecd98cfcef2bc5fbce25f8a6408e926d60c` | wiring 回归 |
| `navigation_core/race_mission.py` | `0251452d238205617d548d5ef646f5840b8d1f4aaf1dc8015ec9c74155126a2f` | 纯状态机 |

- 回归：`python -m pytest lite2_sim/tests/test_race_runtime_wiring.py lite2_sim/tests/test_race_mission.py -q`
  - **20 passed**（10 wiring + 10 mission；Windows pytest atexit 清理报权限错，测试本身 20/20 通过）
- 端到端 harness：`navigation_benchmark/race_runtime_replay.py`
  - 命令：`python navigation_benchmark/race_runtime_replay.py --json docs/acceptance/evidence/race_mission_20261123/runtime_replay.json`
  - 结果：**6/6 PASS，退出码 0**

## 端到端结果

| 场景 | 结果 | 关键事实 |
| --- | --- | --- |
| RACE 全链路 | PASS | 准入 `running` → `waiting_for_map` → 首个短目标 (1.8, 0) → segment 1 → `finishing` → `RACE_FINISH` → 3 拍静止 → `finish_pending`（`finish_report` + dedupe）→ `RACE_ACK` → ledger `succeeded` / mission `completed` |
| 定位失效 | PASS | 失效帧 → mission `waiting_for_map`、goal=None、candidate 0；runtime 将任务置 **paused**（ledger paused）；定位恢复后 `RESUME` → `driving`。注意：runtime 先暂停而不是等模块 fault_timeout；模块级 `input_fault_timeout` 由纯回放覆盖 |
| goal rejected | PASS | 连续 3 次 `HostNode.set_goal` 拒绝 → `failed: goal_rejected_limit`，failures=3，下一拍 ledger `failed` |
| 无进展 | PASS | 3 × 26 s 不前进 → failures=3 → `failed: goal_blocked_limit`（runtime nav 报 blocked），ledger `failed`；纯模块回放覆盖精确的 `goal_timeout_limit` |
| paused 不自动恢复 | PASS | PAUSE 后有效地图/定位下 set_goal 调用数不增、candidate 0；`RESUME` 后恢复选目标 |
| 历史输入回放 | PASS | `docs/acceptance/manual_05mps_20261114.json` 209 帧（178 有效 / 31 定位无效 / 7 地图无效）；**31 个无效帧全部 `waiting_for_map`**，最后 20 个有效帧全部 `driving`；无反向翻转 |

## 历史回放的边界

- 输入源是**录制的状态遥测**（`state.localization`、`state.map_health`），不是完整 bag；地图使用全自由 mock 栅格，位姿取自录制值。
- 覆盖的是输入门禁与状态翻转，不是真实 SLAM/裁判链路。
- 宽拐角 case 仍按 V1 **预期 fail-closed**（`OFFLINE_REPLAY.md`），未改成“继续走”。

## 未覆盖

- 真实地图、真实定位、真实桥/执行链路、真实裁判回执。
- 障碍门禁开启后的避障行为（当前诊断模式）。
- 3 段真实赛道与终点区域现场行为（NEEDS-HW，见 `FIELD_CHECKLIST.md`）。