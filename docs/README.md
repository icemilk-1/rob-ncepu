# 文档索引

本文件是 `docs/` 的唯一索引。**只维护当前有效文档**；旧方案、历史记录、已完成交接和过期审计已移到外部归档（见文末），不进入日常阅读。

## 先读这几份

| 目的 | 权威文件 |
| --- | --- |
| 现场部署与执行顺序 | [部署与现场清单](operations/deployment-checklist.md) |
| 当前验收状态与证据等级 | [验收状态矩阵](audit/验收状态矩阵_20261118.md) |
| 当前架构与调用链 | [架构审计](design/architecture_audit.md) |
| 长期结构治理 | [内聚/耦合治理路线图](design/cohesion_coupling_roadmap_20261122.md) |
| 当前执行计划 | [机载 P0 三项落地计划](design/plans/Lite2机载P0三项落地计划_修订版_20261121.md) · [轻量操控终端落地计划](design/plans/轻量操控终端_落地计划_20261120.md) · [TEB 迁移执行计划](design/plans/TEB迁移执行计划_20261125.md) |
| Nav2 影子轨道（实验，不接运动） | 已下线（2026-11-25 移除 `lite2_sim/nav2` 与 `nav2_motion`；文档归档于 `F:\airace_archive\20261125_nav2_removed\`） |
| 现场协作板（11-23 历史记录） | [多会话协作板](design/coordination_board.md) |
| 自点云过滤与未知区语义 | [self_point_filter_plan.md](design/self_point_filter_plan.md) |
| 测试与配置 | [测试策略](design/testing.md) · [配置索引](design/configuration-index.md) · [模型清单](design/model-manifest.md) |
| 仿真与仓库边界 | [仓库 README 的仿真边界](../README.md) · [工程约定](../CLAUDE.md) |

## subsystems/ — 当前分系统文档

**机载（onboard）**
- [机载架构](subsystems/onboard/ONBOARD_ARCHITECTURE.md) · [ROS 节点图](subsystems/onboard/ROS_NODE_GRAPH.md)
- [机载验收](subsystems/onboard/ACCEPTANCE.md) · [S0 实机运动门禁](subsystems/onboard/S0_REAL_ACCEPTANCE.md)
- [TEB 导航迁移 2026-11-25](subsystems/onboard/TEB_MIGRATION_20261125.md)（前两批已部署；第三批 execute TEB-only + 停滞诊断本地完成、**未部署**；真机低速验收 NEEDS-HW）
- [控制权审计](subsystems/onboard/CONTROL_AUTHORITY_AUDIT.md) · [断网停车测试](subsystems/onboard/NETWORK_DISCONNECT_TEST.md)
- [时延报告](subsystems/onboard/ONBOARD_LATENCY_REPORT.md) · [TF 时效](subsystems/onboard/TF_TIMING_REPORT.md)
- [运行时环境事实](subsystems/onboard/RUNTIME_ENV_FACTS.md)
- 架构图（`subsystems/onboard/diagrams/`）：[TEB 迁移架构对比图](subsystems/onboard/diagrams/TEB迁移架构对比图_20261125.html) · [原有与 TEB 目标架构双图](subsystems/onboard/diagrams/原有与TEB目标架构双图_20261125.html) · [未知探索 TEB 逻辑架构图](subsystems/onboard/diagrams/未知探索_TEB_逻辑架构图.svg) · [机载端架构图 11-24](subsystems/onboard/diagrams/机载端架构图_20261124.html) · [机载端架构图 11-21](subsystems/onboard/diagrams/机载端架构图_20261121.html)
- 报告：[M25 集成](subsystems/onboard/reports/M25_ONBOARD_INTEGRATION_REPORT.md) · [M0 机载基线](subsystems/onboard/reports/M0_ONBOARD_REPORT.md)

**上位机（host_ui）**
- [实机检查清单](subsystems/host_ui/REAL_ROBOT_CHECKLIST.md) · [桌面版使用说明](subsystems/host_ui/桌面版使用说明.md)

**基准（benchmark）**
- [验收说明](subsystems/benchmark/ACCEPTANCE.md) · [实施状态](subsystems/benchmark/IMPLEMENTATION_STATUS.md)

## acceptance/ — 验收证据（路径固定，代码会读取）

- [首次真机自主 GOTO 2026-11-22](acceptance/first_goto_20261122.md)（真机：1 m/2 m GOTO 到达、断网 0.5 s、超时 1.73 s；`sdk_stop_confirmed` OPEN）
- [两小时交付 2026-11-21](acceptance/两小时交付_20261121.md)（L2：真机在线、无运动输出）
- [轻量控制台与开机自启验收](acceptance/lite2_day_candidate_20261120.md)
- [实机姿态恢复](acceptance/real_robot_posture_recovery_20261120.md)
- [仿真探索碰撞诊断](acceptance/official_explore_collision_diagnostic_20261119.md)
- [赛道任务离线回放与现场清单 2026-11-23](acceptance/evidence/race_mission_20261123/OFFLINE_REPLAY.md)（OFFLINE-ONLY：10/10 单测 + 12/12 回放，宽拐角为预期 fail-closed；[runtime 端到端](acceptance/evidence/race_mission_20261123/RUNTIME_E2E.md) 6/6；现场清单同目录）
- 证据附件：`acceptance/evidence/`。代码直接读取的 JSON 见 `host_ui/tests/` 与 `navigation_benchmark/` 的默认参数；这些路径不要改名。

## audit/ — 当前审计

- [验收状态矩阵（11-18 快照）](audit/验收状态矩阵_20261118.md)
- [现场验收状态摘要（11-21 至 11-23 详细口径）](audit/现场验收状态摘要_20261123.md)
- [厂商手册符合性审查](audit/Lite2厂商开发手册符合性审查_20261120.md)

## research/ — 研究参考（非执行依据）

- 文献综述、流程图、研究笔记在 `research/`，用于背景与选型参考。
- 实现与验收以当前计划和验收证据为准，研究文档不作为执行依据。

## vendor/ — 厂商资料

- 接口文档、感知手册、开发要点在 `vendor/`。

## 历史文档

以下内容已移出仓库，存放在 `F:\airace_archive\20261121\docs_pruned_20261121\`（不进 git，git 历史仍可检索）：

- `docs/archive/`：已被取代的迁移方案、旧验收、时间同步报告
- `docs/history/`：11-12 至 11-17 的实施与排障记录（仅保留[控制链路中断恢复 SOP](history/troubleshooting/控制链路中断_持续心跳恢复与排障_20261115.md)）
- `docs/design/plans/`：备赛执行计划、导航 RL 改进计划、自主探索 1114/1115 计划、总体技术方案 v1.3
- `docs/audit/`：代码审计报告 1118、迁移清单 1118
- `docs/subsystems/host_ui/`：AUDIT/REVIEW/两份契约 1114、M0 GUI 报告
- `docs/subsystems/onboard/reports/`：HANDOFF 1119
- `docs/handoff/`：两份 Agent 任务书

需要查历史时直接查外部归档或 `git log -- docs/`，**不要**把旧计划恢复到当前索引。

## 验收等级口径（不得混用）

| 等级 | 含义 |
| --- | --- |
| VERIFIED | 有代码 + 可复现运行日志/测试数字，且与描述一致 |
| OFFLINE-ONLY | 仅在 Windows / 仿真相 / 合成输入下通过 |
| UNVERIFIED | 有代码，无运行证据 |
| NEEDS-HW | 只能上真机判定 |
| BLOCKED | 有明确证据表明当前不可行 |

当前状态速览（完整边界与逐条现场取证见 [现场验收状态摘要 11-21~11-23](audit/现场验收状态摘要_20261123.md)；11-18 快照见 [验收状态矩阵](audit/验收状态矩阵_20261118.md)）：

| 项目 | 当前等级 | 关键边界 |
| --- | --- | --- |
| 官方场地仿真（check / navigate / explore） | OFFLINE-ONLY | 外部工作区通过，仿真不等于实机 |
| 机载 execute 手动遥控与四单元自启 | VERIFIED（手动） | 障碍门禁按操作员决定暂时关闭（DEFERRED）；急停网页复位行为未确认 |
| 自主 GOTO 1 m / 2 m 到点（11-22 run9/run14） | VERIFIED（受限） | 人工升级口径，S0 仍未收口；`sdk_stop_confirmed` OPEN；run17 站立失败需上机前复验 `basic=6` |
| S0 实机运动门禁 | 未收口 / NEEDS-HW | 5 项待闭环；`pose_gate` 当前 `shadow` 只观测不拦截 |
| Nav2 live 轨道 | 已下线（2026-11-25） | 已移除 `lite2_sim/nav2` 并转向 TEB 迁移，历史取证保留于摘要与 `field_20261123/` |
| 定位/建图受压侧 TF 滞后 | OPEN / NEEDS-HW | 空载健康，受压段曾现外推错误，`renice -10` 无可测改善 |
| 指令速度标定 | UNVERIFIED | 可配置上限 0–3 / 当前导航档 1.0 m/s、0.5 rad/s，缺可复现落盘数组 |
| P6-VISION 视觉 | OFFLINE-ONLY | 第 8 阶段离线 15/15 通过；第 9 阶段真机 NEEDS-HW |