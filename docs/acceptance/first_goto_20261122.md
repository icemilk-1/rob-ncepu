# 首次真机自主 GOTO 验收（2026-11-22）

- 目标机：Lite2 / Xavier NX `192.168.1.103`，Ubuntu 18.04 + ROS Melodic（hdl_graph_slam + octomap）
- 环境：教室→空旷走廊；监护人+物理急停全程在位；手机 App 已退出
- 操作员现场决策：导航线速度/角速度范围 **0–3 m/s / 0–3 rad/s 可调**；导航档位 1.0 m/s / 0.5 rad/s；
  GOTO 距离上限 **3.0 m**、单次 ≥2 m；障碍门禁保持关闭（11-21 决定）；未知区按可通行处理（"未知不能记成阻碍"）
- 证据文件：`docs/acceptance/evidence/first_goto_20261122/`（run2–run17 的 JSON/MD，按尝试留档；run17 于 2026-11-23 复核时补收录）

## 1. 结果摘要（按证据分级）

| 项 | 等级 | 证据 |
| --- | --- | --- |
| 最后一次尝试 run17：起立/使能阶段失败 | **VERIFIED（真机，未进入运动）** | run17 `passed=11 / failed=4`：`read_only.basic=1`，检查项「起立确认 basic=6 → FAIL（basic=1）」→「使能请求 → FAIL（机载使能被拒绝：onboard_acquire_not_ready）」→「使能确认 → FAIL（`armed=false`、`mode_confirmed=false`、`reason=onboard_control_unavailable`）」→「运动验收中断 → FAIL（RuntimeError: arm not confirmed）」；`motion` 块为空、无 trail，即**根本没有下发运动**。对照 run16 同套检查 `read_only.basic=6`、`使能确认 armed=true / mode_confirmed=true / reason=enabled` ⇒ **站立与使能本身可达，run17 是单次失败实例**，不构成"姿态链路已坏"的结论。该次 `read_only.battery.percent=98.0`（换电后）。排序依据：本地文件 mtime（run16 16:09:20 → run17 16:16:13）+ 电量序列（24% → 换电 → 98%）；机器人时钟停在 2018 且本 boot 有跳变，**不用 started_at 排序** |
| 首次自主 GOTO 1 m 到达 | **VERIFIED（真机）** | run9：`succeeded/arrived`，位姿推进 0.871 m，停车距离 0.058 m |
| 首次自主 GOTO 2 m 到达 | **VERIFIED（真机）** | run14：目标 2.001 m，`succeeded/arrived`，推进 1.73 m，停车 0.069 m（操作员目视确认有位移） |
| 到点停车 + 零速 | **VERIFIED** | run9/run14 `safety.output` 归零；`zero_reason=no_input` |
| 断网停车 | run9 **VERIFIED** / run14 **FAIL（原因待查）** | run9 `motion.network_loss`：`ok=true`、`state=paused`、`reason=operator_link_timeout`、`zero=true`、`latency_s=0.5`（WS 断开后 0.5 s 任务暂停 + 零速）。run14 同一场景原始记录为 **`ok=false`、`state=null`、`reason=null`、`latency_s=8.03`、`zero=true`**，对应检查项「断网后零速+任务暂停 → FAIL（reason=None，用时 8.03 s）」，计入该场 `failed=2`（另一项为 `sdk_stop_confirmed`）。此前写的"因任务先到达而不可判、非失败"在 run14 JSON 里**没有依据**，已删除；该场 GOTO 确实先 succeeded（`state=succeeded / result=arrived`），但断网检查仍按原始记录记 FAIL，**失败原因待查** |
| 操作者心跳超时停车 | **VERIFIED** | run14：**1.73 s**；run9：2.2 s（`operator_link_timeout`） |
| 电量门禁 fail-closed | **VERIFIED** | run16：24% < 25% 时 GOTO 被 `first_motion_battery_low` 拒绝 |
| 未知区可通行（规划+跟踪+起点气泡贯通） | **VERIFIED** | run9/run14 目标位于未知格仍规划并到达；椅子/墙等实测占用仍阻塞（run12 goal_blocked 于 occupied 0.20 m） |
| 起点自遮挡气泡 | **VERIFIED（配置级 workaround）** | `explore.start_inflate_m=0.10`：run4 起点未知源 0.158 m 判死后解卡；仅忽略机身半宽（0.22–0.30 m）内的格子 |
| 厂商零速回执 `sdk_stop_confirmed` | **OPEN / NEEDS-HW** | 桥已接受停车（`bridge_stop_accepted=true`、stop_id 存在），但厂商零速反馈未落入 runtime 的 0.5 s 关联窗口；run9/run14 均为 false |
| 障碍停车（独立障碍门禁） | **DEFERRED** | 操作员 11-21 决定关闭（`AIRACE_OBSTACLE_GATE=0`），探索前须部署 `obstacle_sensor_node` + 标定 |
| 桥侧 3.0 m/s 硬上限生效 | **本表快照：未加载** | `execution_guard` 已改 3.0 并同步源码，但桥重启命令不在 NOPASSWD 白名单（`sudo: 需要密码`），当前桥仍限 2.0；导航档 1.0 不受影响。**时序括注（2026-11-23 核验）**：本行是 **11-22 白天快照（当时未重启桥）**；当晚 `FREEZE-C1C2-20261122-4` 记桥 v4 上报 `execution.limits=3.0/3.0/3.0`（lstart 00:54:26）。两说各属不同时点，不是矛盾。**活体证据已到位（2026-11-23 复核更正本人先前说法）**：11-23 的 `/api/status` 12 帧中 `link.execution.limits = {max_forward_m_s: 3.0, max_reverse_m_s: 3.0, max_yaw_rad_s: 3.0}` 就是桥侧上报限幅——我先前写的"没有桥侧上报的 execution.limits、3.0 只在 onboard 配置里"是**看错了层**：顶层 `/limits` 才是机载配置（forward 3.0 / **reverse 1.0** / yaw 3.0 / accel 0.6、yaw-accel 1.0，即 C8 档），`/first_motion.max_forward_m_s=3.0` 属首动 profile，三者不可混用。**剩余唯一缺口**：`lite2_live.py` 的 sha256 未采（`build_identity=44bc8fd8fa6cd976b3afb38b012bf015` 是 onboard 构建号，不是桥哈希）。总管裁定：按"**活体上报值优先于静态哈希**"记录例外后放行，风险（部署目录文件被换而进程仍旧）属未证；下批取证补 `sha256sum /home/ysc/airace_deployment_20261114/hardware/lite2_live.py` 并核对执行进程实际加载路径 |
| 指令速度 vs 实测速度标定 | **UNVERIFIED（现场口述，无 run 出处）** | 这组数字在本目录任何 run JSON/MD 里都**不存在**，唯一出处是本文本节文字，故按验收口径降为 UNVERIFIED。记述值：加速度限 0.2 m/s² 时 0.30→0.164、0.60→0.268、1.00→0.106 m/s；调整后 0.30→0.230、0.60→0.370、1.00→0.355 m/s。**派生定性已删**：原写"≈2× 提升、接近厂商手册 0.6 m/s 前向上限"不成立——手册的 0.6 是感知避障示例参数 `forwardVelMax: 0.6`（示例配置值，非设备前向上限），且《厂商手册符合性审查》明确"手册示例速度不构成现场验收值"；偏差也**不是一个统一比例**：1.3×/1.6×/2.8×，且 0.60 命令实测(0.370)高于 1.00 命令(0.355)，随命令非单调。另"桥默认加速度 2.5 m/s²"与协作板 FREEZE-4 记的 `motion_accel_default=0` **相左，标注为口述待核**。1.0 段出现一次地图位姿跳变（5 s 跳 12 m，里程计 0.355 m/s 正常）→ 定位/建图异常待查（该异常是本文档中唯一有场景对应记录的一项） |
| 断网/停机后桥固件保护 | 已有恢复链路 | 桥重启会触发 basic=8/9，复位按钮自动 ssh 恢复（本次未重启桥，NRestarts=0） |

> **位移口径注（2026-11-23 由 run JSON 的 `motion.goto.trail` 重算）**：上表的"位姿推进 0.871 m / 1.73 m"是 **trail 首末点的直线距离**（run9 11 点：`[-0.239, 0.013] → [0.632, 0.021]`＝0.871；run14 21 点：`[-0.001, 0.0] → [1.726, 0.016]`＝1.727），**不是到点位移**。按 `target` 与 `stop_distance_m` 反推的到位位移应为 run9 ≈ 0.999 − 0.058 ＝ 0.94 m、run14 ≈ 2.001 − 0.069 ＝ 1.93 m；即 trail 末点分别比到点少 0.07 m 与 0.21 m，**trail 采样止于到点之前**（约 1–2 拍），故这两个数是下界。`zero_after_stop=true`、`state=succeeded / result=arrived` 不受影响。另 trail 首点非零（起点 x＝−0.239），说明推进量是相对起点位姿算的，不是相对目标算的。

## 2. 本轮定位并修复的问题

1. **`start_blocked` 根因是配置**：`explore.start_inflate_m=0.0` 关闭起点气泡。先设 0.25，
   现场发现站立腿部遮挡的近场未知格可近至 0.158 m，再调 **0.10**（只忽略机身体内）。
2. **未知格被当成障碍**：`allow_unknown` 只作用于旧路径，共享核心规划器/跟踪预检/起点气泡
   都写死 `unknown_blocks=True`。已把 `allow_unknown` 贯通 `exploration_grid.plan_path /
   blocked_mask / start_bubble_mask` 与 `nav.py` 全部调用点（默认 False，部署 True）。
3. **`goal_blocked`**：2 m 目标落入椅子/墙膨胀（run12/13，实测 occupied 0.20 m）→ 工具增加
   **±10°/±20° 自动换点重试**（仍是同一条准入链路）；清图后 run14 一次通过。
4. **控制台单客户端**：浏览器页面在验收运行中途登录会顶掉工具 WS（4001），并释放操控权+全停
   （run10 任务被 cancelled）。运行验收期间须关闭页面；工具已能在断连时落盘部分证据。
5. **相机重启竞态**：nav-stack 重启后 RealSense 曾整体死亡（话题未注册），再次重启 nav-stack 恢复（≈28 Hz）。
6. **CANCEL 报文契约**：必须携带活动任务自己的 `task_id`（`type=task, command=CANCEL`），否则"任务不存在"。

## 3. 安全观察

- 所有场景均未绕过 SafetyCore / execution_guard / 桥租约；取消、断连、超时、电量门禁均 fail-closed。
- 障碍门禁关闭状态下，行进碰撞防护依赖现场监护与物理急停；本记录不构成碰撞保护验收。
- 电量 23% 时结束现场工作（换电/充电后继续）。

## 4. 后续

1. 充电后：桥重启（需人工输一次密码，或扩展 NOPASSWD 白名单）以加载 3.0 硬上限 → 复验 0–3 可调全链路。
2. `sdk_stop_confirmed`：检查桥 `OnboardStopFeedback` 与厂商零速反馈的时延/值域，评估放宽 0.5 s 关联窗。
3. 指令速度标定：**UNVERIFIED，无原始 run 文件**；原写"约 3:1 偏差"不成立（逐段为 1.3×/1.6×/2.8×，且 0.60 段实测高于 1.00 段，随命令非单调），需用带轨迹落盘的复标重做。
4. 自点云过滤（研究工作流产出后按成本排序实施），探索阶段前部署障碍节点+标定。
5. 移动端/浏览器与验收工具的会话互斥提示（单客户端是设计约束，应显式提示）。