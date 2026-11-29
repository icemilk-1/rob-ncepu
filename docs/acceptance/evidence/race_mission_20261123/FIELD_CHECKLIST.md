# 赛道任务现场验收清单（2026-11-23）

读者：现场验收操作员。**所有站立、使能、发目标、急停、恢复均由操作员本人执行**；助手只做部署、只读取证和记录，不 arm、不发目标、不代跑运动。

## 0. 状态机（验收基线）

`waiting_start → waiting_for_map → driving（短目标自动续段）→ finishing（进入终点区域即停车）→ 需外部 confirm_finish + stationary → finish_pending（回执未 ack 保持停车重试）→ completed`

异常出口：`failed / paused / cancelled`。

## 1. 硬门禁（任一不满足即停止）

- [ ] 物理急停可达，监护人到位，现场清空。
- [ ] **障碍门禁**：当前 `AIRACE_OBSTACLE_GATE=0` 是诊断模式。进入自主赛道/探索前，必须部署 `obstacle_sensor_node`、完成实测包络标定并改回 `1` 重启桥；未完成时不得把本清单当作碰撞保护已启用。
- [ ] `lite2_sim/.../navigation_core/race_mission.py` sha256 = `21cee0e1…`；runtime 接线版本由 2b 提供并核对。
- [ ] `airace-vendor-bridge` 为 v4：`lite2_live.py b7b29921…`、`execution_guard.py b8644492…`；桥 `execution.limits=3.0/3.0/3.0`、`motion_accel_default` 无新增。
- [ ] `motion_source` 与实际验收模式一致；若用 Nav2，`nav2.connected=true`、`last_error` 空、`rejected` 不增；**不发任何 Nav2 目标**。
- [ ] `/api/status`：`localization.valid=true` 连续 ≥10 s、`exact_tf=true`、`map_health.valid=true`；`/projected_map` 持续刷新。
- [ ] 无残留 GOTO/探索任务；`armed=false`、`safety.output=0`。
- [ ] 离线回放已通过（`OFFLINE_REPLAY.md` 12/12）且 runtime 端到端通过（`RUNTIME_E2E.md` 6/6，runtime `a342710a…`、wiring `9c9e65fa…`）。

## 2. 现场顺序

### A. 空图开始（只读）

- [ ] 清空/重建地图后启动任务，确认状态停在 `waiting_for_map`，`reason=waiting_for_first_map`，无目标、无运动。
- [ ] 记录 `/api/status` 快照与 mission 事件 `race_started`。

### B. 首份有效地图 + 定位

- [ ] 地图与定位变为有效后，状态进入 `driving`；首个短目标 0.6–2.0 m、位于自由区、视线可达。
- [ ] 只读核对：无目标越界、无未知区目标、无越过障碍门禁的运动。

### C. 短场三段（直道→转弯→直道）

- [ ] 每段到达后自动进入下一段，`segment` 递增；`race_segment_reached` 事件齐全。
- [ ] 途中短目标随观测变化重选，但始终满足距离/自由/视线约束。
- [ ] 操作员随时可拍急停；急停后状态 `paused`、`stop=true`，恢复需走既有 S0/安全流程。

### D. 终点停稳

- [ ] 进入终点区域即 `finishing` 并停车；在外部裁判确认前不产生结束回执。
- [ ] `confirm_finish` 后必须 `stationary=true` 才生成 `finish_report`；未停稳时 `finish_waiting_for_stationary`。
- [ ] 检查 `finish_report`：`task_id`、`status=finished`、`pose`、`dedupe_key=race-finish:<task_id>`。

### E. 模拟裁判收到结束

- [ ] 裁判/上位机收到回执；在 ack 前状态保持 `finish_pending`、机器人保持停车。
- [ ] 人为延迟 ack ≥ `finish_ack_timeout_s`（默认 2 s），确认 `attempt` 递增、无运动。
- [ ] ack 到达后状态 `completed`，任务结束。

## 3. 中止条件（立即停车并记录）

- 定位/地图失效：runtime 会先把任务置 **paused**、零速；**不会自动恢复**。只有输入恢复后由操作员显式 `RESUME`；不恢复则保持停车
- 模块级 fault timeout（默认 10 s）在 runtime 持续 tick 的场景下 → `failed: input_fault_timeout:*`
- 无安全短目标超过 `wait_timeout_s`（默认 12 s）→ `failed: no_safe_goal_timeout`
- 短目标受阻/超时/被拒累计 3 次 → `failed: goal_blocked_limit / goal_timeout_limit / goal_rejected_limit`
- 任何非预期运动、越界、碰撞风险、裁判回执异常
- 急停、操作员接管、桥/定位/地图链路异常

## 4. 宽拐角 case：V1 预期 fail-closed（不得当作自动续段已通过）

离线回放中，短目标被障碍挡住后能合法重选；但绕行到宽拐角时，贪心选择器可能选到向南分支并最终 `no_safe_goal_timeout` **安全停车失败**（fail-closed）。

- **V1 的安全出口就是停车等待**；该 case 是预期回归，不是缺陷，不要求“继续走”。
- 现场赛道应避免死端/宽拐角；若出现该失败，按“失败停车”处理，不得反复重启任务强行续段。
- 是否增加 supervisor/掉头/回退由用户决定。
- `paused` 只能由显式 `resume()` 离开；有效地图/定位不会自动恢复。

## 5. 记录与证据

- mission 事件流（`race_started/race_goal_selected/race_segment_reached/race_finish_*`）
- `/api/status` before/after 快照（定位、地图、armed、safety.output、nav2）
- `finish_report` 原文与 dedupe key
- 任何中止的原因与时间（机器人 RTC 为 2018，跨源排序用 monotonic/序号）
- 现场照片/视频（可选）

## 6. 不做的事

- 助手不 arm、不发目标、不执行 estop_reset/recover。
- 不用 Mock/Shadow/离线回放冒充真机通过。
- 不在障碍门禁关闭时把自主赛道说成“碰撞保护已启用”。