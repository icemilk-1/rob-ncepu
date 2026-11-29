# 赛道任务离线回放（2026-11-23）

## 等级

**OFFLINE-ONLY**。合成 mock 地图 + 纯状态机回放，无 ROS、无机器人、无运动。真机行为仍需现场验收（NEEDS-HW）。

## 被测模块（当前版本）

- `lite2_sim/controllers/sensor_capture/navigation_core/race_mission.py`
- sha256：`0251452d238205617d548d5ef646f5840b8d1f4aaf1dc8015ec9c74155126a2f`
- 模块自带测试：`lite2_sim/tests/test_race_mission.py`
  - 命令：`python -m pytest lite2_sim/tests/test_race_mission.py -q`
  - 结果：**10 passed**
- 回放脚本：`navigation_benchmark/race_mission_replay.py`
  - 命令：`python navigation_benchmark/race_mission_replay.py --json docs/acceptance/evidence/race_mission_20261123/offline_replay.json`
  - 原始结果：`offline_replay.json`（同目录）
  - 结果：**12/12 PASS，退出码 0**

## 本版状态机新增语义

- `paused` 是显式操作员状态：**只有 `resume()` 能离开**；有效地图/定位不会自动恢复，`tick` 返回 `paused` + `stop=true`。
- `note_goal_rejected(reason)`：runtime（地图竞态、准入、规划器）拒绝已选目标时公开计数；第 3 次 → `failed: goal_rejected_limit`，goal 清空。
- 终点仍需外部 `confirm_finish` + `stationary` → `finish_pending` → ack → `completed`。

## 回放场景与结果（12/12）

| 场景 | 结果 | 关键断言 |
| --- | --- | --- |
| 直道→转弯→直道（静态 mock 地图） | PASS | 8 段、9 个短目标；全部 0.6–2.0 m、自由格、视线可达；finishing→finish_pending→completed；`dedupe_key=race-finish:race-replay` |
| 动态观测（仅局部揭示地图） | PASS | 8 段完成；短目标只落在已揭示自由区 |
| **宽拐角避障（预期 fail-closed）** | **PASS（预期）** | 被挡目标合法重选；绕行到宽拐角后选到向南分支，最终 `no_safe_goal_timeout` + `stop=true`；这是 V1 的安全出口，不是“继续走” |
| 重复开始 | PASS | 第二次 `start()` 不重置状态/段号 |
| 急停→显式恢复 | PASS | `paused` + stop；`resume()` 后重新 `driving` |
| paused 不得自动恢复 | PASS | 暂停后即使地图/定位有效，`tick` 仍 `paused`、goal=None、stop=True；只有 `resume()` 离开 |
| 公开 goal rejected | PASS | 3 次 `note_goal_rejected` → `failed: goal_rejected_limit`，goal 清空，事件齐全 |
| 短目标超时 | PASS | 3 次超时 → `failed: goal_timeout_limit` |
| 定位/地图失效超时 | PASS | `waiting_for_map` → `failed: input_fault_timeout:localization_invalid` |
| 无安全短目标超时 | PASS | `waiting_for_clearance` → `failed: no_safe_goal_timeout` |
| 终点未停稳 | PASS | `finishing` + `finish_waiting_for_stationary`，不生成回执 |
| 结束回执丢失 | PASS | `finish_pending` 保持停车，attempt 0→1 重试；确认后才 `completed` |

## 宽拐角 case 的定位（V1 预期）

- 触发：短目标被新障碍挡住 → `race_goal_blocked` 并合法重选（failures=1）→ 绕行。
- 现象：宽拐角处贪心短目标选择器选到向南分支，最终 `no_safe_goal_timeout`，**停车失败**（不碰撞、不越界）。
- 结论：**V1 的安全出口就是停车等待**；本 case 作为预期 fail-closed 回归保留，不改成“继续走”。
- 是否增加 supervisor/掉头/回退由用户决定；未修改 `race_mission.py`。

## 未覆盖 / 待 2b 接线后

- runtime 接线（`HostNode.set_goal`/SafetyCore/execution-guard）后的端到端回放。
- 历史遥测（`AIRACE_REPLAY_TELEMETRY`）经 runtime 的回放。
- 现场真实地图、真实裁判回执链路。
- 障碍门禁开启后的避障行为（当前 `AIRACE_OBSTACLE_GATE=0`，只允许诊断模式）。

## 复现环境

- Windows 10/11，Python 3（仓库测试环境），`PYTHONPATH` 含
  `lite2_sim/controllers/sensor_capture` 与仓库根。
- 不依赖 ROS、不连机器人、不写运行时账本。