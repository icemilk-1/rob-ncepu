# T0b 文档修正执行报告（辅助2号，2026-11-23，总管 8 路核验裁决后）

授权写入范围：`docs/README.md`、`docs/acceptance/first_goto_20261122.md`、本目录。未碰机器人、未 SSH、未跑运动、未动 `host_ui/app/` 与 `lite2_sim/` 任何源文件。**所有改动逐条引 run JSON/MD 原文**（下面每条都标了取数位置）。

## 1. first_goto_20261122.md（6 处，全部按裁决清单）

| # | 改动 | 逐字依据 |
| --- | --- | --- |
| 1 | 断网行改为"run9 VERIFIED / run14 FAIL（原因待查）"，**删除"因任务先到达而不可判、非失败"** | run14 `motion.network_loss`＝`{ok:false, state:null, reason:null, zero:true, latency_s:8.03}`；检查项 21「断网后零速+任务暂停 \| FAIL \| reason=None 用时=8.03s」；该场 `passed=25 / failed=2`，两项 FAIL 恰为 `sdk_stop_confirmed` 与断网 ⇒ 断网确实计入失败。run9 同结构＝`{ok:true, state:paused, reason:operator_link_timeout, zero:true, latency_s:0.5}` |
| 2 | 标定行降为 **UNVERIFIED**，删"≈2×/接近手册 0.6 前向上限"，标注"2.5 m/s² 与 FREEZE-4 `motion_accel_default=0` 相左，口述待核" | 0.230/0.370/0.355 在 `first_goto_20261122/` 全部 run JSON/MD 中不存在（仅本文正文一行）；`vendor/绝影Lite2感知开发手册…txt` 原文 `forwardVelMax: 0.6  #前向速度最大值(m/s)` 属避障示例参数；`audit/Lite2厂商开发手册符合性审查_20261120.md`「手册示例速度不构成该项目的现场验收值」；比例逐段 1.3×/1.6×/2.8× 且 0.60→0.370 > 1.00→0.355（非单调） |
| 3 | §4.3 同步删改"约 3:1 偏差" | 同上 |
| 4 | 收录 run17：证据行 `run2–run16` → `run2–run17`，并新增一行 run17 结果 | run17 `passed=11 / failed=4`；`read_only.basic=1`；「起立确认 basic=6 \| FAIL \| basic=1」→「使能请求 \| FAIL \| 机载使能被拒绝：onboard_acquire_not_ready」→「使能确认 \| FAIL \| armed=false, mode_confirmed=false, reason=onboard_control_unavailable」→「运动验收中断 \| FAIL \| RuntimeError: arm not confirmed」；`motion` 块为空、无 trail。对照 run16 `basic=6`、`armed=true/mode_confirmed=true/reason=enabled` ⇒ 站立与使能可达，run17 为单次失败实例 |
| 5 | 桥 3.0 上限行加时序括注（本表＝11-22 白天未重启桥的快照；当晚 FREEZE-4 后桥上报 3.0/3.0/3.0），**并保留取证缺口** | 括注定案来自总管核验；缺口中我自行复核的部分：`field_20261123/` 全目录 grep `b7b29921` / `execution.limits` / `execution_guard` **无命中**，只有 `09_pid7465_identity_load.txt` 的桥进程 `ps`（PID 5997，lstart 2018-01-28 23:58:25）；`06_context_config_releases.txt` 里的 `limits.max_forward_m_s: 3.0` 是 **onboard 侧配置**，不能当桥已加载证据 |
| 6 | 新增"位移口径注"：0.871 / 1.73 是 **trail 首末点直线距离**，不是到点位移 | run9 `trail` 11 点 `[-0.239,0.013]→[0.632,0.021]`＝0.871；`target=[0.76,0.018]`、`stop_distance_m=0.058` ⇒ 到位位移应 ≈0.94，trail 末点比到点少 0.07 m。run14 `trail` 21 点 `[-0.001,0.0]→[1.726,0.016]`＝1.727；`target=[2.001,0.001]`、`stop_distance_m=0.069` ⇒ 应 ≈1.93，差 0.21 m。两场的 `trail` 末点都早于到点（约 1–2 拍采样），故这两个数是**下界**；`state=succeeded/result=arrived`、`zero_after_stop=true` 不受影响 |

## 2. docs/README.md（按裁决 #5 全 6 项 + 现场推进刷新）

- ①"custom/未知跟踪源"已无残留（该行现在只说"自主 GOTO 到点"，并明确"跟踪源未落证、不能断言 custom"）。
- ②"本 boot 从未运行"改为"**T1 取样时（本 boot 内）relay 尚未启动**"，并按最新 SUMMARY 续写 T2 一次性探针 → T2b 常驻 `connected=true` **72/72 帧**、`rejected=0`、`messages=15`（T2 判据 VERIFIED 通过）。
- ③"感知清理 oneshot"改为 **`Type=simple` 常驻守护**（依据 `两小时交付_20261121.md` 第 66 行"感知单元改为 `Type=simple` 常驻守护"）。
- ④run17 排序依据补上：**本地文件 mtime（run16 16:09:20 → run17 16:16:13）+ 电量序列 24% → 换电 → 98%**，并写明 `started_at` 的机器人时钟不可用于排序。
- ⑤0.871/1.73 标注为 trail 首末点下界，并把 0.07 / 0.21 m 的缺口写成"采样止点原因未定性"，不硬圆。
- ⑥退出码：新增第三次完整复跑并把退出码写进日志本身（`test_offline_rerun_with_exitcode.txt`，末行 `EXITCODE_OF_TEST_OFFLINE=0`，计数仍 838/1 + 401/8 + 76%）。
- 另按 T2b 结果重写定位行：无效帧 **集中在启动加压段 t=0–7 s**、detail 首次取到 `Lookup would require extrapolation into the future`（latest TF 落后点云 **0.6–0.7 s**）、`tf_monitor` 平均延迟 0.437→0.208 s（空载基线 0.070–0.074）、`/projected_map` 0.89–0.95 Hz、`renice -10` 后判据未满足且延迟无改善（0.542→0.211 s，须恢复 nice=0）；并保留"空转窗口结论不得外推到 T4 有目标时、根因仍 OPEN"。
- 补 T4 相关口径：`basic≠6 不得使能`、站立失败即停交总管判读、不强行重试；账本残留 paused GOTO（`active_task_id=…-10-…`，request ≈(2.01,-2.28)）列为 T4 前置处置项；`nav2.last_error` 成功后不清空（v5，替代判据已获批）。

## 3. 我在执行中发现、但裁决清单没有的一条（已由总管裁定，见 §4）

**T4 的 FREEZE-4 硬约束目前不满足**：协作板明文"桥未确认 v4（hash `b7b29921…` + lstart + `execution.limits=3.0/3.0/3.0`）之前，禁止任何运动，含低速短程与八字"。今天全天取证（01–30 号）里**只有桥进程 lstart，没有 `lite2_live.py` 的 sha256，也没有桥侧上报 limits**。这不是我推断出来的风险，是门禁条件本身缺一半证据。已按原样写进 README 与 first_goto 的括注，并单独知会总管与辅助1号；**补采与否由现场决定，我不代跑、也不主张中止别人已给的 GO**。

## 4. FREEZE-4 桥侧门禁例外记录（总管裁定，2026-11-23）

**裁定**：记录例外后放行 T4，依据"活体上报值优先于静态哈希"。（放行时的授权口径是 0.3 m / ≤0.3 m/s 单次；同日稍后用户现场裁决扩为**单次 GOTO ≥10 m、速度以 UI 档位为准**，见 §7 第 1 条。）

| FREEZE-4 三项判据 | 状态 | 证据 / 缺口 |
| --- | --- | --- |
| 桥 `execution.limits = 3.0/3.0/3.0` | **已证** | `field_20261123/03_api_status_samples.txt` 各帧 `link.execution.limits = {max_forward_m_s: 3.0, max_reverse_m_s: 3.0, max_yaw_rad_s: 3.0}`（桥侧上报，非机载配置） |
| 桥进程 lstart 晚于文件 mtime | **已证** | `09_pid7465_identity_load.txt`：PID 5997，lstart 2018-01-28 23:58:25（本 boot 新进程） |
| `lite2_live.py` sha256 = `b7b29921…` | **已闭合（51 号，不再是例外）** | 原记录：全目录 grep `b7b29921` 无命中、`build_identity=44bc8fd8…` 是 onboard 构建号不能当桥哈希。**21:00 补采结果（`51_bridge_hash_limits.txt`）**：`b7b2992173ba8d2fb5a4331c7ad5fab9c1b952256bafc034cd44102c0056af8c` 在两处路径逐字节相同（`…/airace_deployment_20261114/hardware/lite2_live.py` 与 `…/airace_p6_onboard/source/lite2_sim/hardware/lite2_live.py`），且 PID 5997 的 `cwd=/home/ysc/airace_deployment_20261114/hardware`、`exe=/usr/bin/python3.6` 证明**运行进程加载的正是被哈希那份**；lstart 23:58:25 晚于文件 mtime。至此 FREEZE-4 三判据（哈希 + lstart + 上报 `execution.limits=3.0/3.0/3.0`）**全部成立**，"记录例外后放行"已被补证取代，残留风险（部署目录被换而进程仍旧）就此关闭 |

**残留风险（已由 51 号 + 58 号两轮补证闭合）**：原先担心"部署目录文件被替换而进程仍是旧的 ⇒ 活体上报值反映旧二进制"。51 号同时给出**两处路径哈希相同** + **运行进程 `cwd=/home/ysc/airace_deployment_20261114/hardware`、`exe=/usr/bin/python3.6` 指向被哈希的部署目录**，所以该风险在 **11-23 01:xx 那一 boot 内被正面排除**，三判据在那一 boot 齐备。**限定条件（新 boot 必须重取）**：文件哈希是跨 boot 的身份证据，而 `PID/cwd/lstart` 只证明**取样那个 boot** 的加载关系；机器人随后又重启过一次（RTC 新锚点 00:00，证据 57 号），因此新 boot 下继续沿用"三判据齐备"前，需重取 `ps + /proc/<pid>/cwd + 上报 execution.limits`。在此之前正确写法是"**桥文件哈希已证、本 boot 加载关系未重取**"——既不写成"风险已完全排除"，也不退回"例外仍开放"。（原判断过程留档：先按活体优先放行、后补哈希闭合，该处置顺序是总管决定。）

**58 号闭合本 boot 缺口（21:19）**：机器人重启后三项重取齐全——bridge `MainPID 5915`、lstart `Sun Jan 28 23:58:23 2018`、`nice=0`、args `python3 -u lite2_live.py bridge --onboard-control-socket …`；`cwd=/home/ysc/airace_deployment_20261114/hardware`、`exe=/usr/bin/python3.6`；两处 `lite2_live.py` 均 `b7b29921…`；`link.execution.limits=3.0/3.0/3.0`、`command_source=onboard_local`、`obstacle_guard={mode:diagnostic_only, source_missing:true, input_error:no_observation}`、`armed=false / reason=onboard_control_unavailable / depth_age 0.052 fresh / last_error=""`。**结论：例外彻底关闭，FREEZE-4 三判据在当前 boot 齐备**，不再需要"加载关系未重取"的限定；同一 boot 三 unit lstart 为 bridge 23:58:23 / nav-stack 23:58:24 / web-console 23:58:24，RTC 归零后统一从 00:00 起算，跨 boot 读数仍不得互推。

**我自己一个错**：先前我把"3.0"只归到 06 号的机载配置、并据此写"桥侧上报 limits 缺失"，是**看错了层**——顶层 `/limits`（forward 3.0 / **reverse 1.0** / accel 0.6、yaw-accel 1.0）才是机载配置，`/first_motion.max_forward_m_s` 是首动 profile，`link.execution.limits` 才是桥上报。已按正确语义改掉 README 与本文两处，并顺带把三层的区别写进文档，防止后来者再混。

## 5. 总管另两项裁定（不追代码，按证据/口径处理）

- `obstacle_input_error` 在 `AIRACE_OBSTACLE_GATE=0` 下的行为：**按活体证据记 VERIFIED（门禁关闭态不拦运动）**，今晨 GOTO 与 11-23 nav2 运行均未被它拦截；已写进 execute 条目。
- `pose_gate.mode=shadow` ⇒ T4 的 0.3 m / 15° 位姿判据**只有人工中止**，不存在自动拦截；已写进 S0 条目，且禁止任何"自动拦截"表述。


## 6. 复核取数记录（可复现，全部只读）

- 断网/trail/basic：`python -I` 解析 `first_goto_run9/14/16/17.json`，取 `motion.network_loss`、`motion.operator_timeout`、`motion.goto.trail`、`read_only.basic`、`read_only.battery.percent`、`checks[*]`（脚本 `tmp/t0b_probe.py`，输出 `tmp/t0b_out.json`）。
- 桥上报限幅分层：`python -I` 解析 `03_api_status_samples.txt` 的 12 个 status 块，`link.execution.limits`＝3.0/3.0/3.0（桥上报）、顶层 `/limits`＝forward 3.0 / **reverse 1.0** / accel 0.6、yaw-accel 1.0（机载配置）、`/first_motion.max_forward_m_s`＝3.0（profile）、`build_identity`＝`44bc8fd8fa6cd976b3afb38b012bf015`（onboard 构建，非桥哈希）；另 `link.execution.obstacle_guard.source_missing=true`（脚本 `tmp/t0b_check_limits.py`）。
- 姿态：同法取 12 帧 `posture` 块，`action` 集合只有 `{lie}`，`state=ok`、`message="姿态指令已提交，等待机器人确认"`、`age_s` 481.8→495.7 s（脚本 `tmp/t0b_posture.py`）。
- 8-agent T1 复核原始返回已归档为 `T1_review_findings.json`（本目录，逐字未编辑）；其中对 `readiness.observer_only/velocity_blocking`、`posture`、`zero_reason`、桥哈希缺口的判读，已由我逐条自行复算确认，只有桥 limits 那条被总管的活体上报证据更正（见 §4）。


## 7. 追加更新（T4 扩权、Nav2 真实输出、我自己修好的两处坏）

1. **T4 清单 v2（用户 11-23 现场裁决）落档**：单次 GOTO **≥10 m** 已授权、速度以客户端 UI 档位为准，中止线改为 1.5× UI 档位，提交门禁四条件 `basic=6 + armed + loc valid + depth_age<0.3 s`。凡我先前写"0.3 m / ≤0.3 m/s"的框架处已全部改到 v2 口径。
2. **Nav2 状态更新到"已有真实非零输出"，并更正我自己一处检索错**：36 号 i=919 `armed=true` → i=921 `nav_state=following / navigation_state=RUNNING / output.source=nav` → **i=922 `output={linear:0.0, angular:0.4}`、`flags.clamped=true`** → i=923 `stale_depth` 取消、`zero_reason=no_input`；另有 42 号 i=53（dt=87 s）`out=[0.23557, -0.12450]@nav`——**线速度与角速度同时非零**。定级：**Nav2 出口真实运动输出 VERIFIED（受限、单帧级、与取消同拍）**。
   - 我先前根据 36 号写过"**线速度全程 0.0，没有前进**"，这是错的，且错因值得记：我用 `linear":` 键名 grep 28/31/36/37 四个文件都搜不到非零值，就以为数据不存在；实际上时间线把输出存成**紧凑数组 `out:[linear, angular, source]`**，反例在 42 号里。检索方式错 ≠ 证据不存在，这条已写进框架的取数口径。
   - 三条边界保留：两帧都**恰好落在取消那一拍**（持续导航与到点仍未证）、该轮 `last_stop=null`（`sdk_stop_confirmed` 无从判定）、0.236 m/s **无对应 UI 档位记录**（不能判"符合档位"）。
   - 取消后位移按执行会话的二分记法：**约 0.15 m 先于校正、约 0.11 m 与 `map_correction_age_s` 4441→1.865 s 复位同刻，归因待定**，不写成"实际走了 0.26 m"；i=927 后 `basic` 7→1 成因待用户确认，直接关系下一轮能否 arm。
3. **我自己弄坏又修好的一处**：给 first_goto 结果表新增 run17/断网两行时，我在单元格里直接写了含裸竖线的检查项原文（「X | FAIL | Y」），**把 markdown 表格结构打断了**（列数从 3 变 11/5）。已全部改成「X → FAIL（Y）」形式并用脚本逐行校验列数（现 16 行表格全部 3 列）。教训：往表格里塞原文引用前，竖线必须转义或改写；这条也写进 T4 框架的字段口径（引用原文别带裸竖线）。
4. **一条我误报、已收回的**：我在 20:47 见 `37_t4_depth_timeline_1hz.txt` 是 **0 字节**，据此提醒"深度时间线可能没落数"；复查该文件已 ~174 KB 且仍在写入，属启动早期缓冲假象——**单点 size/mtime 不足以判"没落数"**，教训写进框架 §7。
5. **未跟踪问题的准确边界（我先前说宽了）**：我报"first_goto 与 run14 JSON 都未跟踪、有丢失风险"。总管核对 `.gitignore:12` 的 `evidence/` 后裁决：**证据目录不进 git 属设计**，我的告警对 `docs/acceptance/evidence/**` 不成立、撤回；但 `docs/acceptance/first_goto_20261122.md` 本身确属未跟踪，已由总管定向提交 **`ba52b69`**（docs/README.md + first_goto + coordination_board，+313/−46，仅文档、未碰源码与 config）收进版本。结论：写进 evidence/ 的内容要长期留证，须把摘要同步到已跟踪文档（本次已如此处理，并写进框架 §7）。
6. **≥10 m 轮前置已由总管逐条落地**：①桥 `lite2_live.py` 哈希补采派给执行会话（期望 `b7b29921…`，不符停手）；②**UI 档位列为每轮必记**（否则 0.236 m/s 无法判是否超档、1.5× 中止线也无从算）；③障碍门禁关闭与 `pose_gate=shadow` 属操作员已接受风险（监护 + 物理急停兜底），措辞维持"只能人工中止 / 不得写成碰撞保护在位"。三条已写入 `T4_RECORDING_FRAMEWORK.md` §6，并附"现场 01:29:5x 已切回 custom、nav2 源与容器已停"的窗口状态与"custom 与 Nav2 live 定级不得互相顶替"的要求。


## 8. 分级汇总（本次改动后的最终口径）

| 项 | 分级 |
| --- | --- |
| 自主 GOTO 到点（1 m / 2 m，succeeded+arrived） | VERIFIED（真机）；位移数为 trail 下界 |
| run14 断网停车 | FAIL，原因待查（原始 `ok=false/reason=null/8.03 s/zero=true`） |
| 心跳超时、电量 fail-closed、到点零速、未知区参与规划 | VERIFIED（真机，各带窗口与来源限定） |
| 指令速度标定 | UNVERIFIED（无 run 文件） |
| Nav2 relay 连通（T2b 常驻） | VERIFIED（72/72，空转窗口） |
| Nav2 出口运动输出 | VERIFIED（受限、单帧级、与 `stale_depth` 取消同拍；持续导航/到点未证） |
| "三次 GOTO→send_goal 失败→stale"因果链与"fail-closed 正常" | UNVERIFIED（逐次快照未落盘） |
| 定位受压翻转机制 | 方向性 VERIFIED（detail 已取到），根因仍 OPEN；运动态 NEEDS-HW |
| 桥侧 3.0 已加载 | 未定级（FREEZE-4 三项证据缺一半，需现场补采） |
| 离线回归基线 | OFFLINE-ONLY，三次可复现，exit 0 已落盘 |
