# 文档索引

本文件是 `docs/` 的唯一索引。所有文档按"设计 → 部署 → 子系统 → 验收 → 审计 → 历史"归类；正文中的历史路径保留当时写法，不代表当前路径。

## 先读这几份

| 目的 | 权威文件 |
| --- | --- |
| 现场部署与执行顺序 | [部署与现场清单](operations/deployment-checklist.md) |
| 当前验收状态与证据等级 | [验收状态矩阵](audit/验收状态矩阵_20261118.md) |
| 迁移后的目录与代码审计 | [代码审计报告](audit/代码审计报告_20261118.md) · [迁移清单](audit/迁移清单_20261118.md) |
| 机载运行时入口与已知阻塞 | [M25 集成报告](subsystems/onboard/reports/M25_ONBOARD_INTEGRATION_REPORT.md) · [交接分析](subsystems/onboard/reports/HANDOFF_20261119.md) |
| 测试与工程约定 | [测试策略](design/testing.md) · [配置索引](design/configuration-index.md) |

## 目录

### design/ — 设计与参考
- [总体技术方案](design/plans/总体技术方案.md)
- [备赛执行计划](design/plans/备赛执行计划.md)
- [自主探索建图导航实施计划](design/plans/自主探索建图导航实施计划_20261114.md)
- [自主探索剩余工作与详细实施计划](design/plans/自主探索建图导航_剩余工作与详细实施计划_20261115.md)
- [轻量操控终端落地计划](design/plans/轻量操控终端_落地计划_20261120.md)
- [架构审计](design/architecture_audit.md) · [配置索引](design/configuration-index.md) · [模型清单](design/model-manifest.md) · [测试策略](design/testing.md)

### operations/ — 部署与运维
- [部署与现场清单（唯一现场入口）](operations/deployment-checklist.md)

### subsystems/ — 分系统
**机载（onboard）**
- [机载架构](subsystems/onboard/ONBOARD_ARCHITECTURE.md) · [ROS 节点图](subsystems/onboard/ROS_NODE_GRAPH.md)
- [机载验收](subsystems/onboard/ACCEPTANCE.md) · [S0 实机运动门禁](subsystems/onboard/S0_REAL_ACCEPTANCE.md)
- [控制权审计](subsystems/onboard/CONTROL_AUTHORITY_AUDIT.md) · [断网停车测试](subsystems/onboard/NETWORK_DISCONNECT_TEST.md)
- [时延报告](subsystems/onboard/ONBOARD_LATENCY_REPORT.md) · [TF 时效](subsystems/onboard/TF_TIMING_REPORT.md)
- [运行时环境事实](subsystems/onboard/RUNTIME_ENV_FACTS.md) · [机载端架构图](subsystems/onboard/机载端架构图_20261121.html)
- 报告：[M25 集成](subsystems/onboard/reports/M25_ONBOARD_INTEGRATION_REPORT.md) · [M0 机载](subsystems/onboard/reports/M0_ONBOARD_REPORT.md) · [交接分析](subsystems/onboard/reports/HANDOFF_20261119.md)

**上位机（host_ui）**
- [M0 GUI 报告](subsystems/host_ui/M0_GUI_REPORT.md)
- [架构审计](subsystems/host_ui/AUDIT_20261114.md) · [代码评审](subsystems/host_ui/REVIEW_20261114.md)
- [实现契约](subsystems/host_ui/IMPLEMENTATION_CONTRACT_20261114.md) · [探索契约](subsystems/host_ui/EXPLORATION_CONTRACT_20261114.md)
- [实机检查清单](subsystems/host_ui/REAL_ROBOT_CHECKLIST.md) · [桌面版使用说明](subsystems/host_ui/桌面版使用说明.md)
- [轻量控制台说明](subsystems/host_ui/LITE2_CONSOLE_README.md)

**基准（benchmark）**
- [验收说明](subsystems/benchmark/ACCEPTANCE.md) · [实施状态](subsystems/benchmark/IMPLEMENTATION_STATUS.md)

### acceptance/ — 验收证据（路径固定，代码会读取）
- [两小时交付 2026-11-21](acceptance/两小时交付_20261121.md)（L2：真机在线、无运动输出）
- [迁移验证记录](acceptance/迁移验证记录_20261118.md)
- [轻量控制台与开机自启验收](acceptance/lite2_day_candidate_20261120.md)
- [实机姿态恢复](acceptance/real_robot_posture_recovery_20261120.md)
- 证据附件：`acceptance/evidence/`（从 `tmp_test/` 归档的已引用样本）

### audit/ — 审计
- [代码审计报告](audit/代码审计报告_20261118.md) · [迁移清单](audit/迁移清单_20261118.md) · [验收状态矩阵](audit/验收状态矩阵_20261118.md)
- [厂商手册符合性审查](audit/Lite2厂商开发手册符合性审查_20261120.md)

### handoff/ — 开发任务交接
- [Agent A：机载运行时](handoff/AGENT_A_ONBOARD_RUNTIME.md) · [Agent B：GUI 远端](handoff/AGENT_B_GUI_REMOTE.md)

### vendor/ — 厂商资料
- [Lite2 软件接口文档 V1.2.3](vendor/绝影Lite2软件接口文档V1.2.3.pdf) · [接口文本节选](vendor/绝影Lite2软件接口文档_用户提供节选.txt)
- [Lite2 感知开发手册 V2.1.11](<vendor/绝影Lite2感知开发手册 V2.1.11.pdf>) · [感知文本节选](vendor/绝影Lite2感知开发手册_V2.1.11_用户提供文本.txt)
- [厂商手册开发要点](vendor/绝影Lite2厂商手册开发要点.md) · [SLAM 手册对照](vendor/厂商SLAM手册对照与实机复现清单_20261115.md)

### research/ — 研究与教程
- [导航策略流程图](research/导航策略流程图.md) · [文献综述与选型建议](research/四足机器人导航避障文献综述与选型建议.md)
- [顶刊方案思维导图](research/四足机器狗导航_顶刊方案思维导图.md) · [逐篇流程图讲解](research/四足机器人导航避障文献逐篇流程图讲解.md)
- [YOLO 视觉识别教程](research/学徒教程_YOLO视觉识别_20261113.md)
- 研究笔记：`research/notes/`

### history/ — 日期化实施与排障记录
- 实施记录：`history/implementation/`（进度、交接、实验记录）
- 故障排查：`history/troubleshooting/`（雷达、SSH、控制链路、急停恢复等）

### archive/ — 已被取代（只读）
- [迁移方案（历史）](archive/migration_plan.md) · [机载开机自启验收（旧架构）](archive/LITE2_ONBOARD_ACCEPTANCE.md) · [Xavier 时间同步报告](archive/xavier_time_sync_report.md) · [2026-11-16 文件迁移清单](archive/文件迁移清单_20261116.csv)

## 验收等级口径（不得混用）

| 等级 | 含义 |
| --- | --- |
| VERIFIED | 有代码 + 可复现运行日志/测试数字，且与描述一致 |
| OFFLINE-ONLY | 仅在 Windows / 仿真相 / 合成输入下通过 |
| UNVERIFIED | 有代码，无运行证据 |
| NEEDS-HW | 只能上真机判定 |
| BLOCKED | 有明确证据表明当前不可行 |

当前状态摘要（详见[验收状态矩阵](audit/验收状态矩阵_20261118.md)）：
- 仿真：官方场地 check/navigate/explore 通过（仿真不等于实机）。
- 机载影子：软件迁移与定向回归通过；Xavier/aarch64 为 NEEDS-HW；运动输出按设计关闭（BLOCKED）。
- 实机运动：S0 未通过；断连停车、SDK 控制权切换、定位完整时效均未验收。
- 视觉：P6-VISION 第 8 阶段离线通过；第 9 阶段真机未验证。