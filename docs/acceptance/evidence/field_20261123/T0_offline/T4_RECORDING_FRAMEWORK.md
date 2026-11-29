# T4 现场记录框架：Nav2 GOTO（v2 扩权口径，辅助2号，2026-11-23）

用途：给执行会话（辅助1号）与总管在 T4 运动窗口**按同一口径留证**，避免今天反复出现的"数字对不上/层级混用/窗口错位"。本文件只规定记什么、怎么定级；**执行判定与 GO 归总管，运动只由用户本人操作**，本会话不采样、不驱动、不连接机器人。

依据：`docs/acceptance/evidence/field_20261123/T4_CHECKLIST.md` **v2（2026-11-23 用户现场裁决扩权）**、协作板 §8、`03/18/25/28/31/36` 号已验证的 `/api/status` 字段结构。

**v2 授权口径（覆盖我先前写的"0.3 m / ≤0.3 m/s"）**：单次 GOTO **≥10 m 已授权**，**速度以客户端 UI 档位为准**（桥侧硬上限 前进 3.0 / 倒车 1.0 / 角 3.0 仍生效，上限 ≠ 档位）；中止线改为"实测 >1.5× 当前 UI 档位、方向明显不对、位姿单拍 >0.3 m 或 >15°（**pose_gate 仍是 shadow，只能人工判**）、取消/急停后输出非零、通信断、监护人喊停"；提交前输入门禁四项：**`basic=6` + `armed=true` + `loc valid=true` + `depth_age < 0.3 s`**。物理急停、监护人、单客户端、场地 ≥ 目标距离 + 1 m 不变。`stale_depth / localization_invalid(1 s 宽限内恢复) / nav2_suggestion_stale / map_correction_stale` 属"记录不中止"，fail-closed 取消后门禁恢复可自行重试，**同一原因连续两次取消即停手报总管**。

## 1. 必须留的三份快照

| 时点 | 内容 | 说明 |
| --- | --- | --- |
| S-1 发目标前 | **完整 `/api/status` 一块**（不是摘要行） | 记 `link.execution.limits`（应 3.0/3.0/3.0，桥上报）、顶层 `/limits`（机载配置，reverse 仍 1.0 / accel 0.6、1.0）、`/first_motion`、`readiness`、`execution`（含 `depth_age_s`）、`nav2` 整块、`safety.output`、`posture`、`onboard_tasks.active_task_id` |
| S0 基线 | 残留 paused GOTO 处置结果 | 已知 `active_task_id=…-10-…`（≈(2.01,-2.28)）state=paused、`navigation.goal_id` 同值；处置动作与是否 RESUME 必须留痕 |
| S-n 每个门禁/取消 | **before + after 两份完整 status** | 单个事件列表不算证据；协作板明文要求成对快照 |

## 2. 逐字段口径（照抄字段路径，别用口头名）

| 要记的 | JSON 路径 | 今天踩过的坑 |
| --- | --- | --- |
| 是否站起 | `safety.output.flags.basic`（=6 才算站起）、`posture.action/state/message/age_s` | `basic=1` 曾被当普通标志；run17 证明 basic≠6 时 `onboard_acquire_not_ready`、arm 必败。`zero_reason=mode_not_ready` 与 `mode_confirmed=false` 同时出现＝**模式未就绪**，不是"空闲待发" |
| 实际下发速度 | `safety.output.linear / angular / source / zero_reason / flags.clamped` | **上限 ≠ 档位**：`link.execution.limits=3.0/3.0/3.0` 是桥上报上限，v2 要求同时记**客户端 UI 当前档位**，中止线按 1.5× 该档位算。事故窗口形态：`output.source` 由 `idle`→`nav`、`zero_reason` 由 `no_input`→空串、`flags.clamped=true` 出现在 `angular 0.4` 那一帧——这几个字段必须成组记，单记数值会丢语义 |
| 深度新鲜度（v2 新增门禁） | `execution.depth_age_s / depth_fresh` | 提交门要求 `<0.3 s`；11-23 事故正是 `depth` 尖峰（0.5–1.9 s）触发 `stale_depth` 取消，故每帧都要留 `depth_age_s`，尖峰时记 before/after |
| 姿态与使能 | `safety.output.flags.basic / ready_basic`、`posture.action/state/message/age_s`、`execution.armed / mode_confirmed / reason` | `basic=6` 才算站起；`basic=1`＝未站起（run17 与 11-23 T1 窗口都是此态，`posture` 曾提交后 481.8→495.7 s 未获确认）。`zero_reason=mode_not_ready` + `mode_confirmed=false` ＝ **模式未就绪**，不是"空闲待发"；事故后还观察到 `basic 7→1`（转趴），别把趴姿当"停车正常" |
| 到点与停车 | `motion.goto.state / result / stop_distance_m / zero_after_stop` | `trail` 首末点距离是**下界**（末点早于到点，今天测出差 0.07–0.21 m）；位移请同时给 `target` 与 `stop_distance_m` 反推值，别只报 trail |
| 是否被门禁挡 | `readiness.arm_allowed / velocity_allowed / arm_blocking / velocity_blocking / blocking` | 静止窗口里 `velocity_blocking` 含 4 项（含 `obstacle_input_error`），但活体运行不被它挡——**记原始列表，不解释成"会被挡"或"已放行"** |
| 停车回执 | `onboard/last_stop`：`bridge_stop_accepted`、`stop_id`、`candidate_zero`、`sdk_stop_confirmed`、`acknowledgement_scope`、`motion_output_enabled` | "发了 0" ≠ "厂商确认停"；`sdk_stop_confirmed` 至今 false（OPEN），不得写成停车已验收 |
| Nav2 链路 | `nav2` 整块：`connected/messages/rejected/last_seq/age_s/result/result_pending` | `last_error` **成功后不清空**（旧 ENOENT / Errno 111 会残留），已获批准改用 `connected+messages+rejected` 作替代判据 |
| 定位新鲜度 | `localization.valid/exact_tf/reason/age_s/source`、`map_correction_*`、`pose_gate.*` | 无效 detail 原文是 `Lookup would require extrapolation into the future`（latest TF 落后点云 0.6–0.7 s）；`map_correction_age_s` 单调增长在静止期属预期告警；**`pose_gate.mode=shadow` ⇒ 0.3 m/15° 判据只靠人工中止** |
| 时钟 | 只用 `*_monotonic_s` 与采样序号 | 机载 RTC=2018 且本 boot 有跳变；`started_at`/mtime 不可跨源排序（run17 排序只能靠本地 mtime + 电量序列） |

## 3. 采样与归档要求

- 1 Hz 时间线文件（现场已有 `28_t4_timeline_1hz.txt` 机制）+ 每次翻转/门禁事件的**完整 status 快照**成对留存；
- 命名沿用本目录序号规则（31、32…），写进 `field_20261123/` 由执行会话负责；本会话只在 `T0_offline/` 出报告；
- 记录窗口归属：**空转窗口（03/18/25）≠ 运动窗口（T4）**。今天两次误读都源于跨窗口比较，任何"稳定/崩溃"结论必须先写明是哪一段；
- 中止判据按清单 v2：实测线速度/角速度 **>1.5× 当前 UI 档位**、运动方向明显不对（不朝目标/原地打转）、位姿单拍跳变 **>0.3 m 或 >15°**、导航已取消或急停已按而 `safety.output ≠ 0`、通信断开、监护人喊停；
- `nav2_suggestion_stale / goal_rejected / result_expired / transport_event / map_correction_stale / stale_depth / localization_invalid（1 s 宽限内恢复）` **记录不中止**；paused 不自动恢复、不反复 RESUME，**同一原因连续两次取消即停手报总管**；
- 单次授权：**≥10 m 亦可提交**，但仍是一次目标一轮取证；第二次 GOTO 需用户再次授权。

## 4. 定级规则（本框架下 T4 结果能说什么）

| 结果形态 | 可写 | 不可写 |
| --- | --- | --- |
| 出现非零 `output`（11-23 两帧：36 号 i=922 `{linear:0.0, angular:0.4, clamped:true}`；42 号 i=53 `out=[0.2356, -0.1245]@nav`，**均与取消同刻**） | **"Nav2 出口真实运动输出 VERIFIED（受限、单帧级、被 `stale_depth` 中止）"** | "持续导航已验证/可闭环到点"；把 0.236 m/s 当成"按 UI 档位行驶"（该轮档位未记） |
| 发目标→到点 `succeeded/arrived`，且距离与 UI 档位相符 | "Nav2 live 首轮运动 VERIFIED（该轮距离）" | "可连续运行/可直接扩到更大目标"；`last_stop` 为空时不得写"停车已验收" |
| `send_goal` 失败或 `stale` 触发、无运动 | "首轮未达成；fail-closed 行为有 before/after 快照支持" | "fail-closed 已验收"（若仍只有事件列表） |
| 取消后 x/y 漂移伴 `map_correction_age_s` 由 4441 s 复位到 1.87 s | "位移归因待定（地图校正 vs 真实位移）" | 任何"实际走了 X m"的结论 |
| 停在 arm/姿态阶段 | "T4 未进入运动，卡点＝basic≠6" | 任何关于导航质量的结论 |
| 只拿到 `connected=true` 而无目标 | T2/T2b 级 VERIFIED（链路通） | 运动相关任何结论 |
| renice 处置后的延迟读数 | "TF 延迟未改善"（对照空载基线 0.070–0.074 s） | "定位已修"。**基线状态更新**：R1 回退时五处 nice 已全部归 0（`46_rollback_renice_zero.txt` 逐条 `旧 -10/+10 → 0`；`48_rollback_restart_verify.txt` 的 `nice` 表 8864/9272/9325/9329/17693 全 `NI=0`，web-console 已重启为新 PID），**当前基线就是 nice=0**，后续轮次不得再写"待恢复 nice"，也不得把回退前后的延迟混用作对比 |

## 5. 已回答与仍待 T4 运动期数据

**已回答（11-23 事故窗口 + 01:19 相关性核对）**：①到点/取消时 `zero_reason` 回到 **`no_input`**（`source=idle`），静止窗口的 `mode_not_ready` 只是"未就绪"态；②**线速度确有一帧非零**——`42_correlation_011944_011957.txt` i=53 `out=[0.23557, -0.12450]@nav`，线速度与角速度同时非零（约 0.236 m/s、−0.124 rad/s）。**取数教训**：时间线把输出存成紧凑数组 `out:[linear, angular, source]`，按 `linear`/`angular` 键名 grep 会一无所获（我自己踩过这个坑），检索请用 `out":[` 或数值字面量。

**仍待运动期数据三问**：

1. 运动态下 `localization.valid` 会不会再翻（今天所有结论都来自空转或单帧窗口）。
2. **非零输出能否在持续导航下复现**——现有两帧都恰好落在取消那一拍（`nav=cancelled` / `stale_depth`），"按档位稳定行驶"仍未证；请同时记当轮 **UI 档位**，否则 0.236 m/s 无法判"符合还是超出档位"。
3. `last_stop` 为空的轮次能否补到停车回执（两帧事故轮均 `last_stop=null`，决定 `sdk_stop_confirmed` 这条 OPEN 有无收口路径）；取消后 `basic` 7→1 的成因（人工趴下 / 自动）待用户确认，它直接决定下一轮能否 arm。

数据到位后我按同一框架出 `T4_review.md`，不再新开分析线。

## 6. ≥10 m 轮前置（总管 2026-11-23 裁决，逐条落到记录）

| # | 前置 | 记录要求 | 状态 |
| --- | --- | --- | --- |
| 1 | 桥 `lite2_live.py` sha256 补采（期望 `b7b29921…`） | 采样原文与期望值并列写入证据；**不符即停手回报总管**，不得以"活体 limits 正常"替代哈希 | **已闭合（51 号）**：实测 `b7b2992173ba8d2fb5a4331c7ad5fab9c1b952256bafc034cd44102c0056af8c`，两处路径逐字节相同，PID 5997 的 `cwd=/home/ysc/airace_deployment_20261114/hardware` 证明加载即该份；三判据齐备，例外不再需要 |
| 2 | **UI 档位每轮必记**（线速度 + 角速度） | 记提交时生效档位与快照，否则 0.236 m/s、0.4 rad/s 无法判"符合/超档"，中止线 1.5× 也无从算 | **可自动满足**：`/api/status` 的 `nav_config.max_speed_m_s / max_yaw_rad_s` 即生效档位（51、56b 号读数 **0.5 m/s / 0.4 rad/s**，同块含 `tolerance_m 0.3`、`yaw_tolerance_deg 15.0`、`lookahead_m 0.6`、`inflate_m 0.45`、`allow_unknown true`、`motion_source custom`、`goal_snap_radius_m 0.8`、`goal_snap_allow_blocked true`）——**不需要等用户口述**，按帧回读即可；本轮峰值 0.4999 m/s 正是压在 `max_speed_m_s=0.5` 上 |
| 3 | 障碍门禁关闭 + `pose_gate=shadow` | 属**操作员已接受风险**（有监护 + 物理急停兜底），表述维持"位姿判据只能人工中止、不得写成碰撞保护在位"，不升格为"已缓解" | 已接受，不追代码 |

**窗口状态（总管通报 + 证据 50/53/54/56 号）**：11-23 01:29:5x 现场切回 `custom`（nav2 来源与容器均已停，`nav2` 读数为 `null`），01:32:10 custom GOTO **已到达**；因此下一轮 ≥10 m 若要证 Nav2 live，必须**重新起 nav2 来源与容器**并单独定级——custom 到点（11-22 与 11-23 各一轮）不能顶替 Nav2 live 的到点证据，反之亦然。

## 7. 记录格式细则（避免我今天踩过的两个坑）

- **搜非零输出别用键名**：时间线把输出写成紧凑数组 `out:[linear, angular, source]`；按 `"linear":` grep 会全空，请用 `out":[` 或数值字面量，并回到 `safety.output` 完整块确认 `source/zero_reason/flags.clamped`。
- **往 markdown 表格单元格里引原文时，竖线必须转义或改写**（我今天用「X | FAIL | Y」直接打断了两行表格结构）；引用检查项建议写成「检查项 → FAIL（detail）」。
- 单点看到的文件大小/`mtime` 不足以判定"没落数"（37 号曾显示 0 字节，稍后即为 174 KB 正在写入）；判"证据缺失"请隔一次写入复查或看进程是否仍在追加。
- **boot 分段是硬约束（11-23 已出现第二次 boot）**：机器人于本轮再次重启、RTC 归零 00:00，两路采样器自动重连并在文件内以 `RESUME SEGMENT` 标记分段（证据 57 号）。**新 boot 的时间基线、进程 PID、lstart、nice 状态、容器/relay 存活情况都与旧 boot 不可混算**；跨段比较必须先声明各自 boot，否则会出现"用上一 boot 的 lstart 证明这一 boot 的加载"这类无效推断。
- **桥身份结论的分层有效期（本 boot 已闭合，规则仍保留）**：`lite2_live.py` 的 sha256（`b7b29921…`，两处路径一致）是**跨 boot 的文件身份**；`PID/cwd/lstart` 只证明**取样那个 boot** 的加载关系。58 号已在新 boot（RTC 归零后）重取三判据：`MainPID 5915`、lstart 23:58:23、`cwd=/home/ysc/airace_deployment_20261114/hardware`、`exe=/usr/bin/python3.6`、上报 `execution.limits=3.0/3.0/3.0` ⇒ **FREEZE-4 三判据齐备，例外关闭**。今后每次机器人重启后仍须按同样三件重取一次，才能继续引用"加载即被哈希那份"；未重取时写"文件哈希已证、本 boot 加载关系未重取"，不要沿用旧 boot 结论。
- 引用原始坐标时注意三态不同：UI 事件日志的"导航目标 (x,y)"＝**操作员原始点击**；status `nav.goal`＝**接受后（可能已重瞄）**的目标；`pose`＝实际停止点。三列并记才判得出 0.8 m 重瞄是否合适（用户口述点击位置时以口述为准并标注来源）。
- `docs/acceptance/evidence/**` 按 `.gitignore:12` 的 `evidence/` **有意不进 git**（属设计，不是风险）；因此证据目录内的关键结论若要长期留证，应同步摘要进已跟踪文档（本次已把关键更正写入 `docs/README.md` 与 `docs/acceptance/first_goto_20261122.md`，后者由总管定向提交 `ba52b69` 收进版本）。

## 8. 01:32 窗口新增记录项：custom 到达 + 两次 goal_blocked（含一个键名实错）

- **custom 路径 GOTO 已到达（本轮 VERIFIED ×1）**：01:32:10，`basic=6` → 目标 `(1.41, -1.39)` → 3 路径点 → 约 10 s `goal_reached`。**这是切回 custom 后的新基线轮次**，与 11-22 的 1 m/2 m 到点分开记，也与 Nav2 live 分开定级（Nav2 侧至今只有"与取消同拍的非零输出"，无到点）。
- **随后两次 `planning_rejected / shared_core:goal_blocked`，根因是配置量级不匹配，不是障碍真落在目标上**：当时生效吸附半径 **0.30 m** < `nav.inflate_m` **0.45 m** ⇒ 贴墙目标的 0.30 m 邻域内不可能有"已知自由且不在膨胀带内"的候选格，吸附救不回。
- **⚠ 我先前写的"代码语义未变（占用/未知目标一律不移位）"已被第二处补丁部分推翻，更正如下（先写我错在哪，再写现况）**：`56_allowblocked_patch.txt` / `56b_allowblocked_restart_verify.txt` 记录部署侧新增 **`nav.goal_snap_allow_blocked: true`**（代码默认 `False`，`host_ui/app/nav.py:556-557` 读该键），web-console 于 01:38:18 重启（PID 8631）后 `nav_config` 回读为 `goal_snap_radius_m=0.8` + `goal_snap_allow_blocked=true`。**语义确实变了，但变幅比我写的窄得多，我先前"可能把膨胀内格当落点"的说法是错的**：按 `nav.py:186-193` 文档串与 `nav.py:223-226` 实现，开启后只放开"**原始目标格本身必须是已知自由**"这一条前置；候选落点仍要与旧版一样通过**同一份含膨胀 blocked 掩码**（`goal_known_free or allow_blocked_goal_snap` 只放宽入口判据，落点判据未放宽），且注释明写这是"现场操作员批准的有界重瞄（目标格被地图残留点遮挡时，移动到半径内最近的已知空闲格）"。所以：**不会把膨胀带内的格当落点**，风险形态是"落点离操作员选点最多多出 0.8 m"，而非"允许撞墙目标"。
- **由此产生两条可观察判据**：①**回归信号**（辅助1号给出、我记为判据）：若 UI 保存丢键使 `goal_snap_allow_blocked` 回到 false，点残影目标会**再次 `planning_rejected`**——出现即说明键丢了，不要解读成"障碍真的出现在目标上"；②**放宽的代价必须显式记**：重瞄后到达点与操作员选点相差可达 0.8 m，若该偏移把狗送到墙/椅子边，属"落点偏移"而非"规划器失效"，记录时要把原始目标坐标与 `result.goal`/实际落点并列，才能事后判 0.8 m 是否合适。
- **窗口留证与待办（21:25 更新，先前"尚未执行"一句已过期）**：残影 A/B **已执行**，61 号无效首跑、62 号有效轮（下条为引用映射）；仍待做的是 ①同一贴墙目标在 `goal_snap_radius_m=0.8` + `goal_snap_allow_blocked=true` 生效后**是否不再 goal_blocked 的复验**，②簇心/逐格 z 分布只读取证（见上一条 TTL 与 z 带条目）。在这两项完成前，我在 T4_review 里只写"配置已生效并回读、A/B 已做一轮"，**不写"残影已修复"或"goal_blocked 已消除"**。
- **残影 A/B 证据引用映射（21:25 出结果、21:5x 由辅助1号澄清对象，我已逐字核）**：`59_map_source_facts.txt`/`60_config_keycheck_maps.txt`＝地图来源与配置键事实；**`61_ghost_ab.txt` 是无效首跑**（`CENTERS total=0 near_0.1m=0`，探测方法缺陷，不能用它下任何结论）；**`62_ghost_ab_v2.txt` 为有效轮**：`MAP 312x385 res=0.05`、**对象＝occupied(≥50) 连通簇（C0 99 格，脚本只收 `m0.data>=50`）**、关 `incremental_2D_projection` 后 count 仍 99、恢复 true 后 T5–T30 s 恒 99、`CENTERS total=27106 / near_0.1m=79（到质心）`。**引用时必须避开那行 `TARGET cell value=-1` 的误读**：它是质心落在洞上的显示值，不代表对象类型。标准引用句：**"排除 2D 增量投影层（对象＝occupied(≥50) 簇；质心 cell 的 -1 不作对象依据）"**。
- **该 A/B 的判读边界（我作为复核者的三条，写给 T4_review 引用时不越界）**：
  ①**"排除 2D 增量投影层"这一步是成立的**，但支撑点应是"期间 `/projected_map` stamp 持续推进、覆盖 ≥3 个 `full_reproject_interval_s=5.0` 周期（056.5→072.7→088.3→…→112.9）而观测值不变"，不是"6.5 s 没变"（后者时间余量弱，前者才够）。
  ②**"静止 30 s 占据格数不降"这条我先前判成"不具判别力"，说过头了，现收窄为**：它对"**TTL 是否生效**"确实不作判据（本轮 TTL 还没部署，静止期也没有新射线，占据格保持是预期的），但它对"**残影在 2D 还是 3D**"是有判别力的——关掉增量投影后每个 `full_reproject_interval_s=5.0` 周期都由 3D 重建 2D，99 格仍被重建出来，说明 3D 叶本身仍占据。引用时请带上这个区分，别把两种"不能证明"混成一句。
  ③**我提的 z 带假设（`pointcloud_min_z=0.15` vs `occupancy_min_z=0.0` ⇒ [0.0,0.15) 只投影不收点）在 21:5x 被削弱，现降级为次要线索，请按此引用**：它当时的主要支撑是"目标格恒为 -1（未知）却邻近有 3D 点"，而辅助1号已确认**对象是 occupied(≥50) 簇、那行 -1 只是质心落洞**——所以**它不再解释本次残影**（残影格是"有占据且重建得出"，不是"永远拿不到占据"）。该带仍可能解释另一类现象（低 z 处从未被点云命中、因而 never-occupied/never-carved-free 的格），但**不能拿来解释 C6 残影**，除非逐格读数显示确有成员格落在 [0.0,0.15)。另注意其内部张力：`occupancy_min_z=0.0` 意味着**若**低 z 存在占据叶，2D 应显示 100 而非 -1，这本身就与"z 带导致 -1"的用法相矛盾。
  仍值得做的只读取证（不改参数）：下一轮按**每成员格**给出到最近 centers 点的距离与该点 z，若 z 分布确实覆盖 [0.0,0.15) 再重启该假设；否则优先查遮挡/射线与 `sensor_model_min_range=-1.0`（关最小距离，与 costmap `min_obstacle_height` 分属两层，勿混）。
- **⚠ 源码/配置身份与冻结台账不一致（提请总管补记录，我不改任何源文件）**：我实测工作区 `host_ui/app/nav.py` 的 sha256 = **`ac10bd9a2bc4f279…`**，与 56b 号机器人侧读数一致；但该文件相对 git HEAD 本来就有大量既有改动（`git diff --stat`＝388 insertions / 44 deletions），说明**这轮热修是叠加在未提交的本地重构之上**，不只是"机器人侧打了个补丁"。`host_ui/config.json` 同样处于 M 状态；机器人侧 config 哈希 `31a858faceab0685…`、nav.py `ac10bd9a…` **都不在任何已存档 FREEZE 行里**。按协作板 §1/§2（`host_ui/app/*` 写者 30、现场窗口内源码默认全冻结），建议总管补一条解冻/热修记录（含这两个哈希 + `goal_snap_allow_blocked` 语义变更 + config 三键差异），否则下一轮按旧 FREEZE 核对会误判"文件被换"。**部署 config 与本地 config 已分叉**（本地缺 `goal_snap_radius_m`、`goal_snap_allow_blocked`，`tolerance_m=0.3`/`inflate_m=0.45`；机器人侧两键为 0.8/true）——这一句是我自己对比两份文件得出的，55 号只记部署侧改前改后（`55_config_drift_check.txt` 比的是 `config.json` 与 `…bak_stale43_pre`），不要把它当成"本地与部署分叉"的证据引用。
- **⚠ 键名实错（我核代码后纠正，写配置前必看）**：规划函数形参叫 `goal_snap_m`，但**配置文件读的键是 `nav.goal_snap_radius_m`**；该键缺失时才回落 `nav.tolerance_m`（`nav.py:531-535`），生效值再被钳制到 **0.0–1.0**（`nav.py:220-221`）。工作区 `host_ui/config.json` 实测：**`goal_snap_radius_m` 与 `goal_snap_allow_blocked` 两键均缺失**、`tolerance_m=0.3`、`inflate_m=0.45`、`allow_unknown=true`、`motion_source=custom` —— 与机器人侧生效前的 0.30 一致，也说明**本地工作区 config 与部署 config 已经分叉**（部署侧两键为 0.8 / true）。留证：`55_config_drift_check.txt`。**因此把 `goal_snap_m: 0.8` 写进 config 是静默无效的空改动**（不报错、值不变、重启也白重启）；正确键是 `nav.goal_snap_radius_m`（0.8 ≤ 上限 1.0 合法）与 `nav.goal_snap_allow_blocked`。
- **修复是否成立以"生效值回读"为判据**：改完必须从 `/api/status` 的 `nav_config` 回读到 `goal_snap_radius_m=0.8`（已从 0.30 变化）与 `goal_snap_allow_blocked` 的实际取值，再复验同一目标；只看 config 文本或只看重启成功不算修好。本轮 56b 号已按此法回读，**该做法应固定为每轮配置热修的标准步骤**。T4_review 里本项单列为：**"custom 到达 VERIFIED（本轮）×1 + goal_blocked 两次（配置量级根因，已用 0.8 半径 + allow_blocked 放宽，复验待做）"**。
- **TTL 与 z 带的关系（总管推论 + 21:5x 对象澄清后的最终版）**：TTL 衰减作用于 **3D 占据叶本身**，本轮 A/B 已证明残影成员格确实是 occupied(≥50) 且能被全量重投影重建出来 ⇒ **TTL 是这类残影的对口处置**，逻辑闭合；但**不要再用 z 带解释残影本体**（详见上一条判读边界③，该假设已降级，且 `occupancy_min_z=0.0` 与"低 z 被挡成 -1"本身相矛盾）。**主判据＝occupied(≥50) 簇 count 随时间下降**；unknown(-1) 簇变化只算显示层。**处置边界不变：不动 `pointcloud_min_z` / `occupancy_min_z` 等过滤参数（地图语义门禁）**；每成员格的最近 centers 点距离与 z 属构建部署后的顺带只读取证。
- **对象类型问题已解决（辅助1号 21:5x 直接答复，结论对我方质疑不利、对他们有利，按事实记）**：62 号的判别对象**就是 occupied(≥50) 簇**——脚本 `occ` 字典只收 `m0.data >= 50` 的格，BFS 出的 C0 99 格全是检出时占据格，`count` 测的是这些格后续是否仍 ≥50。那行 `TARGET cell=(219,182) value=-1` 是**簇质心恰好落在洞上**的打印假象（centroid 不是成员格），**不能被读成"残影是 unknown 簇"**。⇒ 我先前追问的那个风险（可能测错对象）**不成立**，但问题本身有价值：它暴露了一个**读数格式陷阱——质心/统计行的显示值不等于成员格的类型值**，任何人按打印行反推对象类型都可能翻错。今后记录必须写明"成员格判据（≥50）+ 质心仅为几何量"。
- **同时接受的一处收窄**：`CENTERS near_0.1m=79` 是**到簇质心**的距离统计，不能推"每个占据格在 3D 都有点"；这条只保留为"该区域邻近存在 3D 体素证据"，逐格配对要等下一轮的**每成员格到最近 centers 点距离 + 该点 z**输出。
- **下一轮（TTL 部署后现场验收）协议**（总管增补 + 辅助1号确认一致，按此执行）：同一 ROI 并排输出 **occupied 簇 count 曲线**与 **unknown(-1) 簇 count 曲线**（两条独立）、每个选中 occupied 格的 2D 值序列（-1/0/100）、每成员格到最近 centers 点的距离与该点 z（z 为近似，无 service 直查叶，脚本注释已注明）。**主判据＝occupied(≥50) 簇 count 下降**；unknown 簇被清只算 **UI 显示层改善**，不记作残影修复；"残影已修复"在 occupied 曲线到手前一律不写。纯只读、不动过滤参数。
- **部署链一条事实（非我动作，记录以免日后误判构建失败原因）**：首次 catkin 构建失败源于**工作区残留 `CATKIN_WHITELIST_PACKAGES=message_transformer_cpp_localization`**（旧二进制未变），已改用显式 whitelist 重试；属工作树残留状态问题，与本次补丁内容无关。
- **两层近场参数分开表述（总管采纳）**：octree 侧 `sensor_model_min_range=-1.0`（等于关最小距离保护）与 costmap 侧 `min_obstacle_height: -0.27`（协作板 §7 的待标定项）**分属不同层**，讨论"近场"时不得合并成一个设置。

## 9. "输入冻结"类定级预案（总管 21:5x 要求补；**前置未证实，只作预案**）

现象族：**地图实际不再变化，但 `/projected_map` 的 stamp 看着仍在推进** —— 这类最容易被读成"地图新鲜"。新发现的 octomap 帧回调异常若坐实为每帧失败，就属此族。判死前必须先三分：

| 形态 | 判别读数（全为只读） | 应写成 |
| --- | --- | --- |
| A 静止无新数据（预期） | 点云入流量与静止态一致；无新关键帧；occupied 簇 count 不变 | "静止期地图不生长，属预期"——**不是故障** |
| B 输入在流、地图不更新（真故障） | `/filtered_points`/`/rslidar_points` 仍 ~10 Hz，但 occupied 簇 count 与代表格值序列连续 ≥3 个 `full_reproject_interval_s=5.0` 周期零变化，**且** nav-stack 日志出现**每帧**回调异常/traceback | **BLOCKED（输入冻结）**：地图不得用于新决策；须明写"stamp 推进不代表内容更新" |
| C 地图在更新、规划仍读旧图 | 簇 count 有变化而规划行为不变；规划所用地图源与 `/projected_map` 不同（多源/split-brain） | 归"地图源/接线"缺陷，不得定性成定位或 SLAM 故障 |

配套细则：
- **stamp 不作新鲜度判据**；新鲜度只看"内容指纹"＝occupied 簇 count ＋ 代表格值序列 ＋（可得则）octree 更新计数。
- 与 `map_correction_currently_fresh=false` / `map_correction_age_s` 单调增长**分开设档**：前者是校正年龄告警（静止期属预期），后者才指向"地图内容是否仍在变"。混用会得出假"地图坏"或假"地图新"。
- B 坐实后：本轮运动/建图相关结论整体降为 **BLOCKED**，不得写"定位或建图 VERIFIED"；**TTL 与残影验收同时挂起**（重建通道本身不可信，occupied 曲线下降与否都无意义）。
- 一次采齐的最小取证集（避免二次上机）：回调异常的**频次与首帧时刻 + 栈**、同期 `/filtered_points` 频率、`/projected_map` stamp 序列、occupied 簇 count 序列、octomap 参数快照（`incremental_2D_projection`、`full_reproject_interval_s`、`max_depth`）。
- **现状（21:5x 自查更正：我先前写"未见任何量化日志"是错的，71/72/73 号已在 21:35 落盘）**：已证的部分——①错误串真实存在：journal `run_nav_stack.sh[6029]: [ERROR] An error has occurred during frame callback: Error occured during e…`（71 号，机器人时钟 00:24:09）；②**频次是突发而非恒定每帧**：72 号 `errors per minute` 为 `3,2,1,4,3,1,3,5,5,22,13,1,8,185,78,56`，末 2 分钟合计 **294**——00:23 起激增，但不能读成"每一帧都失败"；③**地图停更的直接读数**：72 号两次采样 `stamp=1517156685.137 / seq=1984 / occ=6495 / free=36061 / unk=77564 / sum32=571936` **完全相同**，注意这比"stamp 推进而内容不变"更强：**seq 也没走**，即该两次采样间地图根本没有新发布；④错误串来源库为 **`/opt/ros/melodic/lib/liboctomap_server.so`（ROS 发行版）**，不是工作区自建的那份（73 号 ldd），所以"改了工作区 octomap 源码却仍出现该错误"并不矛盾，也意味着**补丁必须确认加载的是哪一份库**。
- **仍不足以定级的三点（要按 B 定 BLOCKED，还缺这些）**：a) 两次同 seq 采样**间隔时长未记**——若间隔小于一个发布周期，"停更"不成立，请补采样间隔与第三点采样；b) 缺同期 `/filtered_points`、`/rslidar_points` 入流证据，无法区分"上游无点云（形态 A）"与"有点云但 octomap 不更新（形态 B）"；c) 缺错误与发布停滞的**时序对齐**（首帧错误时刻 vs seq 停止时刻），294 条/2 分钟的分布也尚未与地图 seq 曲线并排。
- 因此本节仍按**预案**引用，T4_review 里最多写"octomap 帧回调错误已见突发（294 条/2 min）且两次地图采样 seq 未变，疑输入冻结，待三项补证定级"，**不得直接写 BLOCKED 或"每帧失败"**。
