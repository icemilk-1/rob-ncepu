# fake relay 门禁协议取证（2026-11-22）

工具：`tmp_test/nav2_gate_evidence.py`（本机回环 fake relay + 真实机载 runtime，零速帧、无运动）。
配置：`nav.motion_source=nav2`、`nav2_motion.enabled=true`、socket `/tmp/airace-nav2-fake.sock`、
`stale_s=0.3/fresh_s=0.2`、`result_actionable_s=0`（自动 2.0 s）。运行前后自动恢复 `motion_source=custom`。

## 已触发（协议证据，非 Nav2 功能证据）

| 门禁 | 结果 | 证据文件 |
| --- | --- | --- |
| `nav2_suggestion_stale` | task paused，`last_stop.acknowledgement_scope=local_bridge_lease_kept`，`safety.output=0` | `nav2_gate_evidence_20180129_002410.json`（场景 A） |
| `nav2_goal_rejected` | task paused，result 门禁 `goal_rejected`，零速 | 同上（场景 B） |
| cmd_vel 接受路径 | relay frames=192 / adapter messages=192 / rejected=0 / age≤0.07 s | 同上（场景 C 采样） |

## 未达成（原因与修复）

- `nav2_result_expired`：多次尝试未出现。两个真实缺陷导致该诊断不可达，均已在
  `FREEZE-C1C2-20261122-1` 中修复：
  1. `runtime._halt` 在持续故障期间每拍重复 `cancel()+discard_result()`，迟到结果在故障清除前
     被丢掉；修复为“同一任务同一原因的重复停车不再重复取消/丢弃”。
  2. `nav2_suggestion` 的旧 reader 在 reconnect 后醒来会 `_fail` 掉新连接（僵尸 reader 竞态），
     造成 `messages=0` 与反复 `silent_at_send`；修复为失败路径只清理自己所属的 socket。
- 取证脚本侧另有两处缺陷已修：`healthy_frames` 曾是不 await 的协程（零帧）；HTTP 轮询曾阻塞
  asyncio 循环，服务器慢 tick 时健康帧断流（改为 `asyncio.to_thread`）。

## 边界与判读

- 本组证据证明的是**机载适配器/门禁/relay 协议**在真实 runtime 上的行为，不证明 Nav2 规划跟踪。
- `min_obstacle_height`、costmap 参数效果、`sdk_stop_confirmed` 均不在本组证据范围。
- 待冻结版本部署后重跑一次，补 `nav2_result_expired` 一条，并按五档归档。