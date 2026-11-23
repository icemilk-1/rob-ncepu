# 文档索引

本文件是 `docs/` 的唯一索引。**只维护当前有效文档**；旧方案、历史记录、已完成交接和过期审计已移到外部归档（见文末），不进入日常阅读。

## 先读这几份

| 目的 | 权威文件 |
| --- | --- |
| 现场部署与执行顺序 | [部署与现场清单](operations/deployment-checklist.md) |
| 当前验收状态与证据等级 | [验收状态矩阵](audit/验收状态矩阵_20261118.md) |
| 当前架构与调用链 | [架构审计](design/architecture_audit.md) |
| 长期结构治理 | [内聚/耦合治理路线图](design/cohesion_coupling_roadmap_20261122.md) |
| 当前执行计划 | [机载 P0 三项落地计划](design/plans/Lite2机载P0三项落地计划_修订版_20261121.md) · [轻量操控终端落地计划](design/plans/轻量操控终端_落地计划_20261120.md) |
| Nav2 影子轨道（实验，不接运动） | [nav2_shadow_track.md](design/nav2_shadow_track.md) |
| 自点云过滤与未知区语义 | [self_point_filter_plan.md](design/self_point_filter_plan.md) |
| 测试与配置 | [测试策略](design/testing.md) · [配置索引](design/configuration-index.md) · [模型清单](design/model-manifest.md) |
| 仿真与仓库边界 | [仓库 README 的仿真边界](../README.md) · [工程约定](../CLAUDE.md) |

## subsystems/ — 当前分系统文档

**机载（onboard）**
- [机载架构](subsystems/onboard/ONBOARD_ARCHITECTURE.md) · [ROS 节点图](subsystems/onboard/ROS_NODE_GRAPH.md)
- [机载验收](subsystems/onboard/ACCEPTANCE.md) · [S0 实机运动门禁](subsystems/onboard/S0_REAL_ACCEPTANCE.md)
- [控制权审计](subsystems/onboard/CONTROL_AUTHORITY_AUDIT.md) · [断网停车测试](subsystems/onboard/NETWORK_DISCONNECT_TEST.md)
- [时延报告](subsystems/onboard/ONBOARD_LATENCY_REPORT.md) · [TF 时效](subsystems/onboard/TF_TIMING_REPORT.md)
- [运行时环境事实](subsystems/onboard/RUNTIME_ENV_FACTS.md) · [机载端架构图](subsystems/onboard/机载端架构图_20261121.html)
- 报告：[M25 集成](subsystems/onboard/reports/M25_ONBOARD_INTEGRATION_REPORT.md) · [M0 机载基线](subsystems/onboard/reports/M0_ONBOARD_REPORT.md)

**上位机（host_ui）**
- [实机检查清单](subsystems/host_ui/REAL_ROBOT_CHECKLIST.md) · [桌面版使用说明](subsystems/host_ui/桌面版使用说明.md)
- [轻量控制台说明](subsystems/host_ui/LITE2_CONSOLE_README.md)（已退役，唯一静态根为 `host_ui/web`）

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

- [验收状态矩阵](audit/验收状态矩阵_20261118.md)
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

当前状态摘要（详见[验收状态矩阵](audit/验收状态矩阵_20261118.md)；**该矩阵是 11-18 快照，未含 11-22 首次 GOTO 与 11-23 只读取证，其"实机运动仍未通过"的结论已被下方分项取代**）：

- 仿真：官方场地 check/navigate/explore 通过（仿真不等于实机）。
- 机载 execute 轨道（手动子项，2026-11-21 现场实测）：四单元自启（三项目单元 + 感知清理单元 `Type=simple` **常驻守护**，非常驻即失效的 oneshot）、站/趴、claim→arm、手动遥控——**其中仅手动遥控按真机 VERIFIED 口径**，站/趴与 claim→arm 属一次性现场记录；急停复位只在经上位机 `estop_reset` 的脚本/API 路径闭环（basic=9→1），浏览器按急停后页面掉线行为**未确认**。障碍门禁按操作员 11-21 决定关闭（**DEFERRED**，探索前须部署 `obstacle_sensor_node` + 实测包络标定后重开）；关闭期间行进碰撞防护依赖**现场监护与物理急停**，不构成碰撞保护验收。障碍门禁关闭态本身已按活体证据核验（总管 11-23 裁定）：11-22 今晨的 GOTO 与 11-23 的 nav2 运行都**没有**被 `readiness.velocity_blocking` 里的 `obstacle_input_error` 拦住，即"门禁确实处于关闭、不会误挡运动"；但 `readiness.obstacle_guard` 仍是 `mode=diagnostic_only / source=input_error / ready=false`（`source_missing=true`），这不代表任何测距/避障保护在位。证据：[两小时交付 2026-11-21](acceptance/两小时交付_20261121.md)、[T1 只读体检](acceptance/evidence/field_20261123/SUMMARY.md)。
- 自主 GOTO 到点：**真机 VERIFIED**（1 m run9、2 m run14 目标 2.001 m，均 `state=succeeded / result=arrived`、`zero_after_stop=true`，位移经操作员目视确认）。**位移数字是 trail 下界，不是到点位移**：0.871 m / 1.73 m 取自 `motion.goto.trail` 首末点直线距离（run9 11 点、run14 21 点），而 trail 末点早于到点，按 `target − stop_distance_m` 反推到位位移应为 ≈0.94 m（停车 0.058 m）与 ≈1.93 m（停车 0.069 m）——两者分别差 0.07 m 与 0.21 m，采样止点原因未定性。**原始 run 自评仍是"自主 GOTO 运动 NEEDS-HW"，本次 VERIFIED 是针对到点观测的人工升级，S0 未因此收口**；跟踪源未落证（run9/run14 的 run 文件里没有 `motion_source` 字段，而 11-22 协作板已记 `motion_source=nav2`），因此**不能断言这两次走的是 custom**。分项：到点停车=机载输出归零（`zero_reason=no_input`，软件侧发 0）；断网 0.5 s（`reason=operator_link_timeout`、`zero=true`）**只有 run9 成立**——run14 同一检查项原始记录是 **FAIL：`reason=null / state=null / latency 8.03 s`（`zero=true`）**，计入该场 `failed=2`，此前"因任务先到达而不可判、非失败"的说法在 JSON 里无依据、已删除，失败原因待查；操作者心跳超时 run14 **1.73 s**、run9 **2.2 s**；电量 24% < 25% fail-closed（run16 `first_motion_battery_low`，且该场 `basic=6`、`armed=true`）；未知区按可通行参与规划与跟踪（**不等于未知区无障碍**：实测占用仍阻塞，run12 `goal_blocked` 于 occupied 0.20 m；该子项依据汇总文档，原始 JSON 未记 unknown 判定）；起点自遮挡气泡为配置级 workaround（`explore.start_inflate_m=0.10`）。下一次自主 GOTO 仍需单次现场授权 + 物理急停 + 监护人 + 短行程，S0 未收口前不得据本行自行发目标。证据：[首次真机自主 GOTO 2026-11-22](acceptance/first_goto_20261122.md)。
- 最后一次尝试（run17）在**起立/使能阶段即失败、未进入运动**：起立确认 FAIL（`read_only.basic=1`，期望 6）、使能被拒（`onboard_acquire_not_ready`）、`使能确认 armed=false / mode_confirmed=false`、`运动验收中断 RuntimeError: arm not confirmed`，`motion` 块为空、无 trail；该场 `passed=11 / failed=4`、电量 98%（换电后）。**排序依据**：本地文件 mtime（run16 16:09:20 → run17 16:16:13，真实时间 11-22）+ 电量序列 24% → 换电 → 98%；`started_at` 是机器人时钟 2018-01-29 00:00:57，本 boot 时钟有跳变，**不用它排序**。对照 run16 同套检查 `basic=6`、`armed=true` 可证**站立与使能本身可达，run17 是单次失败实例**，不是姿态链路已坏。11-23 的 T1 静止窗口同样是未站起态：`posture.action=lie` 12/12 帧、`state=ok`、`message="姿态指令已提交，等待机器人确认"`、`age_s` 481.8→495.7 s（**提交约 8 分钟仍未获确认**），与 `basic=1`、`zero_reason=mode_not_ready`、`mode_confirmed=false` 一致。`first_goto_20261122.md` 原文档只记到 run16，2026-11-23 已补收录 run17。上机前须先复验姿态到 `basic=6`（`basic≠6 不得使能`，站立失败即停、交总管判读、不强行重试——口径见 [T4 现场清单](acceptance/evidence/field_20261123/T4_CHECKLIST.md)）。证据：`docs/acceptance/evidence/first_goto_20261122/first_goto_run17.md`。
- S0 实机运动门禁**整体未收口**（[S0 实机运动门禁](subsystems/onboard/S0_REAL_ACCEPTANCE.md) 首句"当前未通过S0实机运动验收"）。待验证 5 项，缺一不可：①定位原始地图校正（完整定位时效，**校正来源缺失**）、②机载独立障碍门禁（即上条 DEFERRED）、③SDK 控制权切换、④机身包络实测、⑤安全非零候选。另厂商零速回执 `sdk_stop_confirmed` 为 **OPEN / NEEDS-HW**：桥已接受停车（`bridge_stop_accepted=true`、`stop_id` 存在），但厂商零速反馈未落入 runtime 的 0.5 s 关联窗，run9/run14 均 false——**"发了 0"不等于"厂商确认停"**。1.0 m/s 标定段还出现一次地图位姿 5 s 跳 12 m（里程计 0.355 m/s 正常），定位/建图异常待查。**另须写清一条现场口径**：`localization.pose_gate.mode` 当前是 **`shadow`**（11-23 只读取证 12 帧一致，三层 `map_odom/pose_step/correction` 均 `state=tracking`、`would_accept=true`），即**只观测不拦截**；因此 T4 清单里"位姿单拍跳变 >0.3 m 或 >15°"这条中止判据**只能靠人工中止**，不得表述为"系统会自动拦下"（`AIRACE_POSE_GATE=arm` 才进入拦截路径）。
- Nav2 live：**relay 链路已打通（T2b VERIFIED），已出现两帧真实非零输出，但都在取消同刻、未到点**。时间线（2026-11-23 同一 boot；①②③为空转/无目标窗口，④是带输出的事故窗口）：①T1 取样时（本 boot 内）relay 尚未启动——`/dev/shm/airace-nav2-export` 目录不存在、无 `cmd_vel_relay`/`run_xavier_nav2` 进程、`connected=false` + `connect:[Errno 2]`、`messages=0`（12/12 帧）；②T2 用 release `run_field_replay.sh` 默认 `AIRACE_NAV2_SKIP_PROBE=0` 起成**一次性探针**，存活约 14–15 s 后自行退出（两次探针均成功：`NavFn path: 24 poses`、`MPPI vx=0.019 m/s / wz=0.010 rad/s`、relay `frames=1`），退出后 60/60 帧 `connected=false` + `connect:[Errno 111]`；③**T2b 常驻模式（`AIRACE_NAV2_SKIP_PROBE=1`）已通过 T2 判据：`connected=true` 72/72 帧（60 s + 12 s 复核）、`rejected=0`、`messages=15`，docker stats CPU 119% / Mem 251 MiB / 149 pids**。**两个观测坑**：`nav2.last_error` 连接成功后仍保留旧错误串、从不清空（v5，替代判据已获总管批准，不得据此判连接失败）；relay 非 systemd、重启不自启。另：账本残留一条 **paused GOTO**（`active_task_id=…-10-…`，request ≈ (2.01, -2.28)，非终态），处置它已列为 T4 前置之一。"三次 GOTO 均为准入通过→本机规划成功→`send_goal` 失败→`nav2_suggestion_stale`"与"fail-closed 正常"仍只有协作板 §0a 的用户粘贴日志转述、逐次 before/after status 快照未落盘，**记 UNVERIFIED（取证未完成）**。**Nav2 出口真实运动输出：VERIFIED（受限、单帧级、被门禁中止）**，两帧原始证据：①`36_t4_incident_armed_window.txt` i=922（dt≈1472 s）`output={linear:0.0, angular:0.4}`、`source=nav`、`flags.clamped=true`、`nav2_messages=9 / last_seq=21 / last_error=""`，同轮 i=921 已进入 `nav_state=following / navigation_state=RUNNING`；②`42_correlation_011944_011957.txt` i=53（dt=87 s）`out=[0.23557373881340027, -0.12449527531862259, "nav"]`——**线速度与角速度同时非零**（约 0.236 m/s、−0.124 rad/s），但该帧 `nav=cancelled`、`nav_msg=stale_depth`、`depth_age=0.477 s`、`last_stop=null`，前后帧均为 `[0.0, 0.0, "idle"]`。边界必须写清：**两帧都恰好落在取消那一拍，持续导航下的前进未验证、目标未到达**，0.236 m/s 是否等同当时 UI 档位未记，`last_stop` 缺失使 `sdk_stop_confirmed` 无从判定；取消后 i=924→925 的 x 位移与 `map_correction_age_s` 4441→1.865 s 复位同刻，按执行会话的二分记法：**约 0.15 m 先于校正、约 0.11 m 与校正同刻，归因仍待定**，不得写成"实际走了 0.26 m"。另 i=927 之后 `basic` 7→1（人工趴下还是自动，待用户确认），下一轮 arm 会再次被 `basic≠6` 挡住。授权已按用户 11-23 现场裁决扩为**单次 GOTO ≥10 m、速度以客户端 UI 档位为准**（清单 v2，输入门禁＝`basic=6` + `armed=true` + `loc valid` + `depth_age<0.3 s`；中止线＝实测 >1.5× UI 档位、方向异常、位姿单拍 >0.3 m/15°（**pose_gate 仍 shadow，只能人工判**）、取消/急停后输出非零、通信断、监护人喊停；同一原因连续两次取消即停手报总管）。**运动只由用户本人执行**；≥10 m 到点闭环仍未验证。此行与上面自主 GOTO 到点是两条独立轨道，不互相否定。证据：[T1/T2/T2b/T4 SUMMARY](acceptance/evidence/field_20261123/SUMMARY.md)、[T4 清单 v2](acceptance/evidence/field_20261123/T4_CHECKLIST.md)、[事故窗口](acceptance/evidence/field_20261123/36_t4_incident_armed_window.txt)、[01:19 相关性核对](acceptance/evidence/field_20261123/42_correlation_011944_011957.txt)。
- 定位/建图根因：**"稀疏发布"表述作废、补丁前提撤销，受压侧首次抓到机制线索，根因仍 OPEN**。①总管读机器人侧原版代码坐实：`map2odom_publisher.py`（`0093a70c…`，1093 B，厂商原始 mtime 2021-03-24）**本来就是 10 Hz 缓存重播**（`rospy.Rate(10.0)` + 每拍 `sendTransform(..., rospy.Time.now(), ...)`，首帧校正前发 identity），所以不存在"待部署的 10 Hz 重播补丁"，T3 关闭。②空载旁证：T1 12 帧与 T2 退出后 60 帧 `localization.valid / exact_tf` 全 true、`reason=matched_at_cloud_stamp`；`/hdl_graph_slam/odom2pub` 35 s **0 帧**（静止期校正源稀疏属正常）而 map→odom 仍 ~30–32 Hz 重播、平均延迟 0.070–0.074 s ≤ 0.1 s 基线 ⇒ **重播循环在跑，未停摆**。③**受压侧新证据（T2b 常驻容器，空转无目标）**：60 帧里 53 帧 valid，7 个无效帧**集中在启动加压段 t=0–7 s**（5 帧 Extrapolation + 1 帧 `matched_pose_expired`），另有 t=75 s 单帧 expired；detail 首次取到，全部为 `Lookup would require extrapolation into the future`（**latest TF 落后点云 0.6–0.7 s**，`base_link→map`）；同期 `tf_monitor` 平均延迟 **0.437→0.208 s、max 0.662 s**（空载基线 0.070–0.074 s）、`/projected_map` 降至 0.89–0.95 Hz（基线 1.37–1.48，协作板旧记录 ~2.2 Hz）、`/rslidar_points` 仍 10.0 Hz 未断流；整机 CPU 饱和（load 8.98–13.86 / nproc=6）。④`renice -10`（map2odom 与 ingress，总管预授权、未重启进程）后 15 s 复采：前 4 帧连续无效→后 11 帧 valid，tf 平均延迟 0.542→0.211 s，**"15 s 内 ≤1 次单帧翻转且 tf 平均延迟 ≤0.15 s"未满足，renice 对 TF 延迟无可测改善**；现场结束后须恢复 `nice=0`。**边界**：以上全部是空转/无目标窗口，**不得外推到 T4 有目标时**；未复现≠已修，运动态与受压态的连续稳定性仍属 NEEDS-HW。证据：[T2b 分析](acceptance/evidence/field_20261123/25_t2b_analysis.md)、[T1/T2/T2b SUMMARY](acceptance/evidence/field_20261123/SUMMARY.md)。
- 指令速度标定：**UNVERIFIED**（仅现场口径记述，run JSON/MD 里查无此数组，不可复现）。记述值：0.30/0.60/1.00 m/s 命令实测 0.230/0.370/0.355 m/s——偏差分别约 **1.3×/1.6×/2.8×**，且 0.60 段实测高于 1.00 段（随命令**非单调**），不能用一个"3:1"或"≈2×"概括；实测最高 0.355 m/s 也明显低于手册避障示例参数 `forwardVelMax: 0.6`（那是示例配置值，不是设备前向上限，《厂商手册符合性审查》另写明"示例速度不构成现场验收值"）。按 C2 展示口径必须分列：**可配置上限 0–3（m/s、m/s²、rad/s）／当前导航档 1.0 m/s、0.5 rad/s**，标定命令不是推荐速度。加速度两处口径待核：标定记录说"桥默认加速度 2.5 m/s² / 3.0 rad/s²"，而协作板 FREEZE-4 记桥 `motion_accel_default=0`（含义为不设默认、按每帧下发值），二者相左，属口述待核。**桥侧 3.0 硬上限不是矛盾而是时序，且已有活体证据**：`first_goto` 那行"未加载、当前桥仍限 2.0"是 11-22 白天（未重启桥）的快照；当晚 FREEZE-4 部署后，11-23 的 `/api/status` 12 帧里 `link.execution.limits = {max_forward 3.0, max_reverse 3.0, max_yaw 3.0}` 就是**桥侧上报值**（另两处 3.0 分属不同层，不可混用：顶层 `/limits` 是机载配置，仍为 reverse 1.0、accel 0.6/1.0 即 C8 档；`/first_motion/max_forward_m_s=3.0` 是首动 profile）。**唯一遗留缺口**：`lite2_live.py` 的 sha256 未采（`build_identity=44bc8fd8…` 是 onboard 构建，不是桥哈希），总管按"活体上报值优先于静态哈希"**记录例外后放行**，风险（部署目录被换而进程仍旧）未证，列入下批取证 `sha256sum …/hardware/lite2_live.py`。另按 C2 口径再强调一次：**上限 3.0 不等于档位**，T4 用 ≤0.3 m/s。
- 视觉：P6-VISION 第 8 阶段离线通过；第 9 阶段真机未验证。