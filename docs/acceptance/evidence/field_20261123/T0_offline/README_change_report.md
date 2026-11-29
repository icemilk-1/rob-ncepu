# T0-2 docs/README.md 状态摘要修正报告（辅助2号，2026-11-23）

- 授权范围：总管分派，**`docs/README.md` 是本会话唯一获准写入的源文件**，且只动末尾"当前状态摘要"这一段。
- 改动清单：`README_status_summary.diff`（`git diff --no-index` 对重建的 before 段生成，只含本会话改动；仿真行与视觉行作为上下文出现，**未被修改**）。
- 方法：先按 `docs/acceptance/first_goto_20261122.md` + `docs/subsystems/onboard/S0_REAL_ACCEPTANCE.md` 起草，再用 9 个只读 agent 的工作流对撞（6 条陈述各一个反驳者 + 完整性批评者 + 跨文档一致性审计 + 操作员误读测试）。**初稿 6 条全被判 OVERSTATED**，据证重写成第二稿。

## 1. 初稿被抓出来的错（逐条，全部有据）

| 初稿说法 | 证据实际说什么 | 出处 |
| --- | --- | --- |
| 自主 GOTO（**custom 跟踪源**）VERIFIED | run9/run14 的 JSON/MD **没有 `motion_source` 字段**，全 acceptance 目录 grep 无命中；协作板 §0 反而记 11-22 夜 `motion_source=nav2`。该限定词属推断 | `coordination_board.md`；`first_goto_run9.json` |
| 断网 **0.5 s** 停车（并入"均 VERIFIED"） | 0.5 s 只出自 run9；run14 同场景原始记录 **FAIL / 8.03 s、reason=None**，汇总文档注明"任务先到达、不可判" | `first_goto_run14.md` 第 31 行 |
| 心跳超时 1.73 s | run14 1.73 s **且 run9 2.2 s**，初稿漏了后者 | `first_goto_20261122.md` 第 17 行 |
| 真机 VERIFIED（无出处说明） | run9/run14/**run17** 每份 MD 表头与 JSON `grades.autonomous_goto_motion` 自评都是 **NEEDS-HW**；VERIFIED 是靠"操作员目视确认位移"的人工升级 | `first_goto_run9.md` 第 6 行、`first_goto_run9.json` |
| 未知区可通行 VERIFIED | 汇总文档口径是"规划+跟踪+起点气泡贯通"，且**实测占用仍阻塞**（run12 `goal_blocked` occupied 0.20 m）；原始 JSON 无 unknown 判定字段 | `first_goto_20261122.md` 第 19 行 |
| S0 未收口 = 差 SDK 控制权切换 + 定位时效 | S0 文档列的是 **5 项**：定位原始地图校正、机载独立障碍门禁、SDK 控制权切换、机身包络、安全非零候选；初稿漏 3 项 | `S0_REAL_ACCEPTANCE.md` 第 5 行 |
| Nav2 live **NEEDS-HW** + "fail-closed 正常" | "三次 GOTO 均…"的因果链唯一来源是协作板 §0a 的用户粘贴日志转述，逐次 before/after 快照未落盘（按协作板自身取证口径不能只有事件列表）；而 relay 从未启动这一负结论已有 T1 正式证据（VERIFIED）。应拆成"已取证阻塞 + 待取证行为" | `coordination_board.md` §0a / 现场取证口径；`field_20261123/SUMMARY.md` |
| 指令速度标定 **VERIFIED** | 0.230/0.370/0.355 在任何 run 文件里都不存在，只出现在叙述性文档一行 → 按口径最多 **UNVERIFIED**；"约 3:1"只对 1.00 段成立（1.3×/1.6×/2.8×，且非单调）；"接近手册 0.6 m/s 前向上限"错——0.6 是避障示例参数 `forwardVelMax`，且手册审查文档写明"示例速度不构成现场验收值"，0.355 也只有 0.6 的约 59% | `first_goto_20261122.md:24`；`vendor/绝影Lite2感知开发手册…txt`；`audit/Lite2厂商开发手册符合性审查_20261120.md` |
| 三单元自启 / 防护"低速与物理急停" / 急停恢复 VERIFIED | 权威矩阵与 11-21 证据都是**四单元**（三项目单元 + 感知清理 oneshot）；证据原文是"依赖**现场监护**与物理急停"（当前档 1.0 m/s、阶段限速已删，不存在"低速"兜底）；急停只闭环了脚本/API 的 `estop_reset`，**浏览器急停后页面掉线未确认** | `两小时交付_20261121.md` 第 25、64、130 行；`audit/验收状态矩阵_20261118.md:32` |

## 2. 本会话自己查出的新事实（不在任何文档里）

**run17 未被验收文档收录**：`docs/acceptance/evidence/first_goto_20261122/first_goto_run17.md` 是最新一次尝试，结果 **11 通过 / 4 失败**，卡在**起立与使能**：`起立确认 basic=6 FAIL（basic=1）`、`使能被拒 onboard_acquire_not_ready`、`arm not confirmed` → 未进入运动。而 `first_goto_20261122.md` 第 7 行只写"证据文件：run2–run16"。

含义：现场真正的当前卡点可能是"能否站起并拿到 arm"，而不是导航本身。该次还记录 `first_motion` profile 生效为 `3.0/3.0/3.0`、`max_travel_m=2.5`、电量 98%。

## 3. 我**没有**改的东西（以及原因）

- **官方仿真那一行**（`check/navigate/explore 通过`）：我一度按证据改成"explore 不写通过"（11-19 修复后 5/5 零碰撞但均以"无可达前沿/`map_complete`"提前终止，覆盖率 16.21% < 碰撞基线 34.80%，诊断文档自己写"不把提前停止说成覆盖成功"）。**用户 2026-11-23 明确指示：仿真和实机分开，本次不需要动官方仿真**，故已逐字节还原，diff 中该行是上下文。此发现移交仿真轨道 owner。
- **视觉 P6-VISION 行**：同理还原（原句方向与证据一致，只是没打等级标签）。
- **其他所有文件**：CLAUDE.md、协作板、验收矩阵、S0 文档、部署清单、onboard/host_ui 分系统文档**一律未动**，发现的问题作为移交项列在 §4。

## 4. 移交总管的项（本会话无权处理）

1. **CLAUDE.md:69 与摘要直接冲突**（blocker）：CLAUDE.md 写"自主 GOTO 运动仍待 S0 现场验收"，而 run9/run14 已到点成功。两边都别改写历史：建议 CLAUDE.md 拆成"到点 VERIFIED／S0 未收口／Nav2 live 未达成"三件事。本会话无 CLAUDE.md 写权限。
2. **README:84 指向的验收矩阵是 11-18 快照**，仍写"一切实机运动仍未通过"，与 11-22 证据相反。我只在摘要行加了括注提示过期，矩阵本体待 owner 更新（同类过期：`subsystems/onboard/ACCEPTANCE.md`（11-17）、`operations/deployment-checklist.md`（11-21 第 30/158 行）、`subsystems/host_ui/REAL_ROBOT_CHECKLIST.md`（11-14）、`subsystems/onboard/S0_REAL_ACCEPTANCE.md`（仍写"电量 17%"））。
3. **摘要缺 RACE 与冻结窗口**：C9/C9a/C10 的 RACE 状态（10/112/12-12/6-6、**未冻结未部署**、custom 跟踪、paused 不自动恢复、终点须外部 confirm+ack、`RACE_FINISH/RACE_ACK` 仅内部 mock 语义、禁止内置固定航点）以及"2026-11-23 源码默认全冻结、T1–T4 进行中、relay 非 systemd 重启不自启"都没进摘要。补这两条需要扩写段落，**等总管批准再动**。
4. **桥侧 3.0 硬上限两处口径相左**（`first_goto:23` 未加载仍限 2.0 vs `FREEZE-4` 已部署 3.0/3.0/3.0）：我在摘要里写成了"两处相左、需现场核对"，没有选边。
5. **取证字段缺口（建议进 v5）**：验收工具的 run 文件不记 `motion_source`，导致"custom 还是 nav2"无法事后判定；`unknown 判定`同样没落字段。
6. 仿真 explore 的"通过"表述问题（§3 第一条），移交仿真轨道。

## 5. 二次更新（同日晚，现场推进到 T2 之后）

辅助1号的 T2 在同一 boot 内执行完毕，我第一稿的 Nav2 行随之过期，已按 `field_20261123/SUMMARY.md` 的 T1b/T2 段重写；**这也是本会话第二次改 Nav2 行**（`README_status_summary.diff` 现在是最终态，摘要段共 9 个 bullet）：

- 原写"本 boot 容器/relay 从未运行"→ 只对 T1 窗口成立。T2 实测：`run_field_replay.sh` 默认 `AIRACE_NAV2_SKIP_PROBE=0` 是**一次性探针**，容器存活 ~14–15 s，期间 `nav2.connected=true`、`messages` 0→8、`rejected=0`，两次探针均成功（NavFn 24 poses、MPPI vx=0.019 / wz=0.010），探针成功即退出；退出后 60/60 帧 `connected=false` + **Errno 111**（不再是 ENOENT）。
- 新增一条**定位根因口径更正**：原版 `map2odom_publisher.py` 本来就是 10 Hz 缓存重播（`rospy.Rate(10.0)` + 每拍 `sendTransform(..., rospy.Time.now(), ...)`），"稀疏发布"根因作废、"待部署 10 Hz 补丁"撤销；旁证为 `tf_monitor` ~30–32 Hz、平均延迟 0.07 s、`odom2pub` 35 s 零帧、T1 12 帧与 T2 退出后 60 帧 `valid/exact_tf` 全 true。**但容器加压瞬间读到过一次 `valid=false / reason=no_fresh_timestamp_matched_tf`（detail 未赶上），故根因保持 OPEN，未复现 ≠ 已修。**
- 同时记下两条现场事实：`active_task_id=…-10-…`（≈(2.01, -2.28)）state=paused 非终态（T2 门禁 2 因此停手）；`nav2.last_error` 连接成功后不清空旧值（建议 v5 观测项）。
- **窗口错位的坑（写给我自己的 agent，也写给复核者）**：03 号＝T1 窗口（容器未起，ENOENT），18 号＝T2 探针退出后 60 帧（Errno 111），09/16/21 号＝启动加压瞬间。任何"localization 崩了 / relay 正常"的判断都必须先绑定窗口时点，跨窗口比较无效。

## 6. 定级

- 摘要里 11-22 真机到点 GOTO、断连/超时/电量 fail-closed、relay 未启动的负结论：**VERIFIED（真机，有落盘 run 文件/T1 证据）**，但均带窗口与口径限定。
- run17 起立/使能失败：**VERIFIED（有 run17 原始 MD）**，但只有一次、未定性根因。
- "三次 GOTO→send_goal 失败→stale"因果链与"fail-closed 正常"：**UNVERIFIED（取证未完成）**。
- 指令速度标定：**UNVERIFIED（无原始 run 文件）**。
- S0 收口、SDK 控制权切换、定位时效、障碍门禁：**NEEDS-HW / DEFERRED**，未收口。
