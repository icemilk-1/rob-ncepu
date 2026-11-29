# T4 现场执行清单 v2：Nav2 GOTO 扩权版（2026-11-23）

**执行人：用户本人。** 辅助1号只读取证，总管验收。助手不 arm、不发目标、不代跑。

**授权（用户 2026-11-23 现场裁决，已入决定台账）**：单次 GOTO **≥10 m 可提交，速度以客户端 UI 档位为准**。物理急停、监护人、单客户端、输入门禁不变。

## 0. 每次提交前的输入门禁（三项齐备才发目标）

- [ ] **basic=6**（站立确认，趴姿与过渡中不得使能/发目标）
- [ ] **armed=true**（`execution.reason` 无 onboard_control_unavailable / not_ready）
- [ ] **loc valid=true 且 depth_age < 0.3 s**（界面或状态同时满足；深度尖峰 0.5–1.9 s 会触发 `stale_depth` 取消——等它回落再发）
- [ ] 单客户端：只有你的操作页，关闭其它页面/预览面板
- [ ] 物理急停在手、监护人到位、场地清空 ≥ 目标距离 + 1 m

## 1. 步骤

1. 站立 → 确认 basic=6 → 使能 → 零速自检（arm 后不发目标，输出恒 0）。
2. 在 UI 设定速度档位（以客户端限速为准；桥侧硬上限 前进 3.0 / 倒车 1.0 / 角 3.0 仍生效）。
3. 门禁三项满足时提交目标（≥10 m 亦授权）。
4. 运行中：手不离急停；参考中止线（下节）。
5. 到达或取消后：确认输出归零；记录 `last_stop` 块与 `sdk_stop_confirmed`（如任务被取消可能为空，如实记录）；disarm 视需要。

## 2. 中止线（任一 → 立即急停）

- 实测速度 > **1.5 × 当前 UI 档位**
- 运动方向明显不对（不朝目标/原地打转）
- 位姿单拍跳变 > **0.3 m** 或 > **15°**（pose_gate 仍是 shadow——**只能靠人工中止**，不可写成自动拦截）
- 导航已取消/急停已按而输出非零
- 通信断开、监护人喊停

## 3. 记录但不中止（交总管判定）

`stale_depth` / `localization_invalid`（1 s 宽限内恢复）/ `nav2_suggestion_stale` / `map_correction_stale`——fail-closed 取消属预期，记录现场后可在门禁恢复时**自行重试**；同一原因连续两次取消即停手报总管。

## 4. 本轮回答的问题

Nav2 出口在真实负载下能否持续闭环驱动到 ≥10 m 目标并安全停车；每轮取证：目标/距离、UI 档位、三输入门禁、运动期 1 Hz 采样、每次取消的 before/after、last_stop/sdk_stop_confirmed。

## 5. 收尾（本场结束后）

- 恢复 `nice -10`（map2odom/ingress）→ 0
- octomap `full_reproject_interval_s` 内存态 30 s 随 octomap 重启即回 5 s（无需手动，除非要求）
- 热修 `FIELD-HOTFIX-NAV2-GRACE-20261123` 并入下一 FREEZE 并回填文档（v5）
- `last_error` 不清空、`armed=false` 可进入 following、set_goal fail-fast 三项 v5 缺陷入板