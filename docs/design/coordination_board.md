# 多会话协作板（Nav2 实机轨道）

- 更新：2026-11-23
- 目的：避免同一文件被两个会话同时写、避免按过期哈希部署、避免“文件新、进程旧”。

## 0a. 2026-11-23 总管接管（当前有效）

**分工（用户 2026-11-23 指定）**：本会话「总管」负责计划、设计、验收；执行会话 `airace-clean-02`（辅助弟）负责部署与只读取证；**实机运动仍只由用户本人执行**。历史 owner（30/2b/d9/e0）会话不在场；其单写者表继续作为文件归属参考，现场窗口内源码默认全冻结，任何解冻由总管批准并记录。

**现场事实（2026-11-23 上午，用户粘贴 runtime 日志）**：机器人已上电、`motion_source=nav2`。三次 GOTO 均为准入通过→本机规划成功→`send_goal` 失败（relay 未连接）→仍切 nav2 来源→~0.7 s 后 `nav2_suggestion_stale` 停车+暂停。**fail-closed 正常，无运动输出**。判定：Nav2 容器/relay 未运行或 socket 不可达（relay 由 `run_xavier_nav2_field.sh live` 手动启动，非 systemd，重启后不自启）。准入时定位有效，但 map→odom 10 Hz 重播补丁状态未确认（昨晚哈希 `0093a70c…` 未变）。

**任务队列（验收由总管按五档分级把关）**：

| ID | 任务 | 执行者 | 验收判据 | 状态 |
| --- | --- | --- | --- | --- |
| T1 | 只读体检：安全状态、relay/socket/容器、map2odom 哈希+lstart+nice、TF/定位 10 s 稳定性采样 | 辅助1号 | 证据落盘 `docs/acceptance/evidence/field_20261123/` | **验收 PASS**（容器层 BLOCKED 缺 sudo；relay 未启动坐实；renice 已随重启消失） |
| T1b | 只读补查：PID 7465 身份、tf_monitor map odom 基线、odom2pub 静止期帧率 | 辅助1号 | 平均延迟 ≤0.1 s 为健康基线 | **验收 PASS**：7465=厂商 bridge.service 本体（勿动）；map→odom 重播 ~30 Hz、平均延迟 0.070–0.074 s（健康）；odom2pub 静止 35 s 零帧（预期）；**重播循环未停摆** |
| T2 | 启动 Nav2 容器/relay；验收采样 | 辅助1号 | 同左 | **relay PASS**（SKIP_PROBE=1 常驻，connected 72/72、rejected=0、messages=15；last_error 旧串不清空→替代判据批准，v5）。定位：60 帧 53 valid，翻转定性=**TF 重播负载下滞后 ~0.6 s→ingress 精确 lookup 外推**（tf 频率 32 Hz 但平均延迟 0.2–0.44 s；雷达 10 Hz 未断流；容器仅用 1.2 核，cpus 2 处置无效已撤）。**处置：renice -10 map2odom+ingress（已预授权执行）→ 15 s 复采（≤1 单帧翻转且延迟 ≤0.15 s）→ 即放 T4**。T4 前置 basic=6 已入清单 |
| T3 | **关闭（无需处置）**：原"10 Hz 重播补丁"撤销（厂商原版即重播）；T1b 实测重播健康（30 Hz/0.07 s），"CPU 停摆"假设本窗口未获证据。**昨晚 valid 翻转根因仍 OPEN**（今日未复现，不宣称已修）。v5 观测项：重播延迟 >0.1 s 告警、运动期 localization 翻转采样 | — | — | 关闭 |
| T4 | **扩权后**：单次 GOTO ≥10 m 可提交，速度以 UI 档位为准 | **用户本人** | 见 T4_CHECKLIST v2（custom 模式下：basic=6 + armed + loc valid + depth_age<0.3 s；无 nav2 连接项） | **已切回 custom（用户裁决，01:29:5x）**：config 两字段 `motion_source=custom`、`nav2_motion.enabled=false`（备份 `config.json.bak_nav2mode_20261123`=55aa1e47…；新 config b8fe0653…），web-console PID 22321 lstart 晚于文件；**Nav2 容器已停**（可逆）；核验 5/5 帧 motion_source=custom、nav2 块 null、loc valid、安全干净。此前两轮失败定性=代码缺陷非资源（见热修行）；custom 为 11-22 已验证路径，等用户站立提交 |

**总管决定（2026-11-23）**：①`set_goal` 在 `motion_source=nav2` 且 relay 未连接时应 fail-fast 拒绝目标（现在“仍按本机规划跟踪”文案与实际行为矛盾）——记为 **v5 待办**，现场窗口内不改 `node.py`（冻结范围）；②RACE 部署与 motion_source 扩展继续等用户决定，不阻塞 T1–T4；③**撤销冗余的 map2odom 10 Hz 补丁**（见 T3 修订），不在现场窗口内给厂商文件打无依据的补丁；④CPU 饱和（静止 load 9/6 核）列为 T4 前置风险：T2 启动容器会再加压，若 localization 在 T2 后开始翻转，先做负载处置再谈运动。

**现场窗口热修 #2：落点吸附（2026-11-23 01:37，总管授权 + 四步取证，随机器人重启存活）**：`FIELD-HOTFIX-GOALSNAP-20261123`——①`host_ui/app/nav.py` 机器人侧 `ac10bd9a2bc4f279…`（新增 `allow_blocked_goal_snap`：仅当 `nav.goal_snap_allow_blocked=true` 时，目标格被障碍/未知/残影遮挡也允许移到 ≤`goal_snap_radius_m` 内最近已知空闲格；候选落点仍须通过同一份含膨胀 blocked 掩码；默认 False）；②部署 config `31a858faceab0685…` 增 `nav.goal_snap_radius_m=0.8` + `nav.goal_snap_allow_blocked=true`（本地仓库 config 未含这两键，**本地/部署分叉已记录**，勿按旧 FREEZE 判"文件被换"）；③UI 保存会丢未知键（v5，保存后须回读补回）。触发缺陷：`goal_snap_radius_m` 默认 0.3 < `inflate_m` 0.45 ⇒ 贴墙目标必拒（01:32:25/28 两次 goal_blocked 实例）。本地回归：host 839 passed/1 skip + lite2 408 passed/8 skip + exit 0（新增 test_blocked_goal_snap_relocates_when_operator_enables 等）。
**Nav2 启动宽限修复（本地完成，未部署）**：`nav2_suggestion.py` 目标启动独立宽限（`_goal_sent_at`/`_goal_grace_until`，默认 6 s < stuck_timeout 8 s；**本目标首帧接管即结束宽限**，不被旧帧/重连掩盖；send_goal 先记时刻后发送、失败回滚；status 增 `goal_grace_remaining_s`/`last_goal_age_s`）+ `runtime._setup_nav2_source` 透传 `nav2_motion.goal_grace_s` + `config.py` stale_s 钳制留痕（缺陷②可见化，上界仍 2.0）。本地回归全绿；**切回 nav2 前须先部署并做零速自检**。
**测试基线代次（勿跨代对账）**：G1 = 381 passed / 75%（FREEZE-4 前）→ G2 = host 838 / lite2 401（RACE 接线后）→ **G3 = host 839 / lite2 408 / 覆盖 76% / exit 0（GOALSNAP 热修后；辅助2号第五次复跑逐项吻合 2026-11-23 21:21）**。v5：计时敏感用例（真实 sleep 积分，`test_mock_runs_two_seconds_*` 类）不适配共用工作树并行跑，改造方向=虚拟时钟步进且仍走公开 API。

**现场窗口热修 #3：心跳阈值与导航容差（2026-11-23 00:52，`FIELD-TUNE-HEARTBEAT-TOLERANCE-20261123`）**：部署 config 三键（备份 92eec7d8…→新 e52aa47a…，diff 三行）——`safety.nav_operator_timeout_s 1.5→3.0`（无线链路心跳抖动 1.5–1.7 s 误触发"操控者离开"致频繁自动解除；**代价：真实失联检测延迟 +1.5 s，物理急停与看护不变**，经用户现场需要采纳）；`nav.tolerance_m 0.3→0.5`、`nav.yaw_tolerance_deg 15→25`（到点踏步）。重启 web-console 回读生效；60 s 基线 operator_link_timeout=0、execution_control_lost=0。**UI 保存会覆盖外部写入**（本 boot 已发生两起：00:32 容差、00:36 速度），外部改配置须与用户约定勿存屏。执行控制租约（桥侧）超时未改，出现 execution_control_lost 另议。

**残影根因根治：octomap TTL 时间衰减（2026-11-23 夜，`FIELD-PATCH-OCTOMAP-TTL-20261123`）**：
- **根因链**：残影=3D 占据叶永无自由射线可达（A/B：occupied 簇 99 格、30 s 零清除、3D centers 有点、2D 全量重投影无效）；厂商手册无任何在线清除机制；上位机整帧替换无污染；另有独立故障——octomap 帧回调异常（构建负载下 185/min）致 /projected_map 冻结（seq/stamp 两次相同）。
- **补丁**：在机器人真实基底（jueying ws，C6 冻结 5088f911…）上仅叠加 TTL——占据叶记最后命中时间（wall time），每 5 s 与全量重投影同节拍清扫：超 `occupied_ttl_s=5.0` 未再命中且距传感器 `ttl_decay_range_m=8.0` 内的叶衰减为自由，随后强制全量重建；视野外记忆保留；0=关闭。改动 = cpp +80/−1、h +22、cfg +2、launch +2（diff 审查逐行确认无其它变动）；合并版哈希 cpp 8e290e10…/h e92d5d9f…/cfg 9664d936…/launch d78efbb0…。
- **部署状态**：构建 rc=0（node 7717e6fe…、lib d99cbfd1…），补丁实证在 lib（grep/nm/proc maps 三证）；nav-stack 重启（PID 5598 lstart 00:28:32）；dynparam 5.0/8.0 生效；**60 s 空闲基线 PASS：帧回调错误 0、/projected_map seq 481→503 推进 ~1.6 Hz、map_health valid、loc valid**；TTL journal 每 5 s 出现 `decayed 177–415 leaves`。
- **验收口径**：旧 C0 簇消失归因重启（不得记 TTL 证据）；决定性验收 = 新人走过测试（轨迹 occupied ≤10 s 降近 0、墙簇 ±5% 保留）+ 三件套（2D 值序列/叶 occupancy+z/双曲线）。回滚 = 恢复备份源码重编（旧 .so 已被覆盖，不能单拷二进制回滚）。
- 部署链事实：工作区残留 `CATKIN_WHITELIST_PACKAGES` 曾致首编 exit 2（已恢复原值+回读）；同机重编译是建图干扰源（构建窗口已记证据）。
**现场窗口热修（2026-11-23 01:07）→ 01:35 已回退**：`FIELD-HOTFIX-NAV2-GRACE-20261123` 部署后经 3 轮实机验证仍失败，用户裁决回退（R1）：`nav2_suggestion.py` 恢复 `c4e76183…`（.bak）、config 恢复 `stale_s 0.3`（.bak）、nice 全归 0、octomap `full_reproject_interval_s` 回 5.0；容器保持运行、`motion_source=nav2` 不动（=11-22 夜状态）。**根因保留（v5 必修，调参救不了）**：①`host_ui/app/config.py:257-258` 把 `nav2_motion.stale_s` 静默钳到 [0.1, 2.0]（部署 3.0 实际生效 2.0，无告警）；②首帧宽限（含热修补丁的 `_connected_at` 重开）只在 `_received_monotonic==0` 时生效——目标前收到过旧建议帧则不覆盖，而 Nav2 规划首帧需 2–5 s ⇒ 目标下发 1.3–2 s 内必判 `nav2_suggestion_stale`。修复方向：goal-start 宽限独立于旧帧（以 goal 时刻计宽限，宽限内 poll 返回 waiting-zero）；config 钳制上界与告警待议。**当前 Nav2 运动 = BLOCKED（代码缺陷），非参数/资源问题**；custom 路径仍为 11-22 已验证状态。

## 0. 2026-11-22 夜暂停（明日接手）

**已落地（现场）**
- `FREEZE-C1C2-20261122-4` 已部署：桥 v4（`lite2_live b7b29921…`、lstart 00:54:26、`execution.limits=3.0/3.0/3.0`、`motion_accel_default=0`）；host v4（`node.py a8cfc723…`、`base.py 2404eb9b…`、config 字段合并、web 滑块）。
- 地图 S1 **VERIFIED on Xavier**：`octomap_server_node 7a7cf57b…`、`full_reproject_interval_s=5.0`、`incremental_2D_projection=true`、`/projected_map` ~2.2 Hz；残影行为未验证。
- Nav2 live：`motion_source=nav2`、`nav2.connected=true`、`last_error=""`、`rejected=0`；**尚未完成任何 Nav2 运动首轮**。
- `AIRACE_DEBUG_PROFILE=first_motion` 已从桥 unit 移除；reverse=1.0 已写盘且用户本轮明确接受（保守，测试后回 3.0）。

**当前阻塞**
- 定位 `localization.valid` 在 0.1–0.5 s 内反复翻转，车无法动。根因：map→odom 只在稀疏 `odom2pub` 校正时发布；ingress 按每个点云 stamp 做 exact lookup，两校正之间 `ExtrapolationException` ⇒ `exact_tf=false`。不是 /odom 断流、不是 graph_active、不是 Nav2。
- d9 暂停时**没有**改 `map2odom_publisher.py`（hash `0093a70c…` 未变、未重启，lstart 01:15:50），只做了运行期 `renice -10`（PID 21826）；**明日先 `renice 0` 复原**，再做 10 Hz 重播补丁。最后 `localization.valid=false`（TF 外推 + CPU 饱和）、`motion_source=nav2`、`nav2.connected=true`、`last_error=silent_at_send`。安全状态：探索已取消、无 GOTO、armed=false、basic=6、无运动。

**明日顺序**
1. 确认安全状态（armed=false、output=0、无任务）与 map2odom 最终状态；未验证稳定则恢复备份。
2. 只重启 `map2odom_publisher`（不动 hdl/octomap/桥）；确认 `tf_echo map base_link` 当前时间连续 10 s 不 extrapolate、`localization.valid` 连续 10 s true、`exact_tf=true`。
3. 用户站立/使能 → **0.3 m / ≤0.3 m/s 单次 GOTO**；中止 >0.45 m/s 或 >0.5 m；`nav2_*` 记录不中止。
4. 首轮后再测地图残影两步（`/projected_map` stamp + `octomap_point_cloud_centers`）；最后把 reverse 恢复 3.0（`set_limits`，不需要重启桥）。
5. v5 待办：桥启动正向公告 accel 来源；map2odom 10 Hz 重播/ingress 有界 grace；`config.py` first_motion↔reverse 注释。

## 1. 单写者（Single Writer）

| 区域 | Owner | 文件范围 |
| --- | --- | --- |
| 宿主配置 / 前端 / 结构 | airace-clean-30（大总管） | `host_ui/app/config.py`、`host_ui/app/node.py`（非 nav2 段）、`host_ui/app/{posture,operator,mapping,safety,recording,telemetry,exploration}_*.py`、`host_ui/web/*`、`host_ui/config.json`、`host_ui/config.example.json`、`host_ui/tests/*` 中配置/前端/门面测试、`docs/design/cohesion_*` |
| Nav2 运行时 / 机载桥 | airace-clean-2b | `lite2_sim/onboard/*`、`lite2_sim/nav2/*`、`lite2_sim/hardware/{execution_guard,lite2_live,bridge_runtime,onboard_ros_ingress,perception_config}.py`、`lite2_sim/tests/test_nav2_*`、`docs/design/nav2_shadow_track.md` |
| 现场部署 / 证据 | 实机执行测试者（d9） | 机器人 release 目录与 systemd、`deploy/`、`docs/acceptance/evidence/nav2_shadow_20261122/*`、现场脚本；**只做部署、健康检查、按用户指令取证，不执行实机测试、不发起运动** |
| 实机测试执行 | **用户本人** | 所有真实运动与实机测试；助手只写要求/清单/停止条件，不派发、不代跑 |
| 独立复核 | 辅助小弟（e0） | 只读；发现通过消息返回，不改仓库文件、不发起运动 |

规则：
1. 一个文件同一时刻只有一个写者；其他人只读。
2. 需要改别人文件时，先发消息申请，得到 owner 明确回复后再动；不得“就近修一下”。
3. `node.py` 的 nav2 分支（`_nav2_active`、`_setup_nav2_source`、`_nav2_stale`、tick 三行、`set_goal` nav2 分支）由 2b 定义，但文件写者仍是 30；2b 改动须先申请。
4. d9 与 e0 永远不写源码；d9 只复制已冻结产物到机器人。
5. **`host_ui/app/node.py` 属于 C1/C5 的冻结范围**：nav2 侧文件冻结时，node.py 同步冻结；窗口内 30 不得写 node.py，否则会出现“nav2 文件已冻结、宿主调用方仍在改”的半冻结。

## 2. 冻结窗口（Freeze）

部署前必须由 owner 宣布冻结：

```
FREEZE freeze_id=<short> area=<area> tests=<N> sha256=<hash> mtime=<...> files=<file1,file2,...>
```

冻结期间：
- owner 不再写这些文件；
- d9 只同步冻结版本，并按四步取证：
  `本地 sha256 → 上传 → 机器人侧 sha256 → 传输时刻`；
- 上传后用 `ps -o lstart=` 对照文件 mtime，防止“文件新、进程旧”；
- 现场窗口结束或 owner 发 `UNFREEZE freeze_id=<short>` 后，才允许继续改。

**e0 的复核结论只对 `freeze_id` 有效**：哈希变化或 UNFREEZE 后自动作废，无需重新声明；审计输出必须带“本次快照 mtime + sha256 前 16 位”。

**上机后第一轮（C1）**：不 arm → arm 不给目标（`safety.output` 恒 0、无下发、`last_stop` 未写）→ 急停一次（`paused_reason=estop`、nav2 建议不再消费）→ ≤0.5 m / ≤0.3 m/s 短行程；之后才做 1 m GOTO 与门禁结果故意触发。

### 动态层 / `allow_unknown` 风险（行为选择已定；风险处置交现场）

- **行为选择**：用户本会话答复“2”——动态过期格落 unknown、`allow_unknown` 保持 true。**风险是否接受不在本会话代签**；e0 会话原话为“保持现状，交现场操作员”，由现场在启用时确认。
- **当前不可达（N/A-with-trigger）**：C1 配置是 C 方案（static `/projected_map` 做结构、动态层不作为 Nav2 地图源）+ `motion_source=custom` + custom `allow_unknown=false` ⇒ `_expired` 写出的 unknown 根本不进入 Nav2/ custom 的可通行集，本条风险不可达。
- **触发条件**（任一成立即重新打开，需现场操作员确认）：①启用 A 方案（Nav2 地图源切 `/p5_dynamic_map`）；②`motion_source=nav2` 且动态层成为地图源；③`enable_dynamic_map_layer=true` 改变 host UI 地图源（同时检查 split-brain 修复）。
- **观测**：C3 试跑须打印 `dynamic_obstacle_layer.status()` 的 `hits/free_rays/cleared/occupied/revision`；`cleared` 长期为 0 说明“3 次连续自由证据”凑不满，是走廊堵塞真因。
- **审计**：e0 在 FREEZE 后按冻结值审计；C1 切 nav2 时把“触发条件是否成立”作为独立检查项。

## 3. 当前活动变更（2026-11-22）

**C2 展示口径**：任何现场可读文本（config UI、事件文案、`last_stop`/`_fault_detail`、文档）里的速度数字必须取自**生效值**；硬上限与当前设定值必须分开标注（例如“上限 3.0 / 当前 1.0”），不得把钳制常量写成实际档位。

用户决定：**先完成 `graph_active` 解耦与 costmap 参数，并经辅助小弟只读复核，再上机**；直接 live Nav2 部署暂缓。

| ID | 变更 | Owner | 涉及文件 | 状态 |
| --- | --- | --- | --- | --- |
| C1 | graph_active 解耦 + costmap C 方案 | 2b（node.py 写者 30） | `transport.py`、`ingress`、`shadow_params.yaml`、`nav2_suggestion.py`、`host_ui/app/node.py`（冻结范围）、tests | **上机阻塞前置**；未冻结。**行为选择**：用户本会话答复“2”——动态过期格落 unknown、`allow_unknown` 保持 true；**风险处置**：e0 会话收到“保持现状，交现场操作员”，由现场在启用时确认，不写成“已接受风险”。C1 配置下该风险 **N/A-with-trigger**（见 §2） |
| C2 | 速度/角速度/加速度统一 0–3 | 30 + 2b | 30: `config.py`、`config*.json`、`web/*`、`state.py`、测试（已完成）；2b: `shadow_params.yaml`、`execution_guard.py`、`lite2_live.py` 加速度默认 | 30 完成并通过定向 44 passed；2b 待并入同一冻结；**需加一条跨层相等测试**（`execution_guard` 3.0 == config 3.0），任一侧单独改动即红 |
| C3 | 动态图层试跑（只观测） | d9 | 无源码；机器人上手动起节点 | 进行中，不接导航 |
| C4 | H1 静止实验（read_until 停发） | d9 | 无源码 | 待数据 |
| C5 | 直接 live Nav2 首轮 0.3 m | d9 部署、用户执行 | 冻结产物 | **待部署**；1 m 仍未授权，首轮按 §8 |
| C6 | 地图残影：周期全量 2D 重投影 | 30 | vendor `OctomapServer.cpp/.h/cfg` | 代码完成；需 Xavier 重建 `octomap_server`；若全量重建后残影仍在 → 3D octree 没有自由射线（遮挡/量程/时钟），不是投影层 |
| C7 | 加速度端到端可调（v4） | 2b + 30 | `onboard/transport.py`、`lite2_live.py`、`node.py`、`transports/base.py`、`web/*`、tests | 代码完成；桥不再读 `obstacle_calibration` 的 accel；待 e0 审计与部署 |
| C8 | 速度/八字调参 | 30 | `host_ui/config.json`、`web/*` | 导航 0.5/0.4、accel 0.6/1.0、lookahead 0.6 + adaptive；待现场复测；若 `decision_reason=coverage_sweep` 则是覆盖条带不是振荡 |
| C9 | 独立赛道任务（RACE） | 30 纯模块 + 2b runtime 接线 | `navigation_core/race_mission.py 0251452d…`、`lite2_sim/tests/test_race_mission.py 6a104746…`、`lite2_sim/onboard/runtime.py a342710a…`、`lite2_sim/tests/test_race_runtime_wiring.py 9c9e65fa…` | 纯模块 10 passed；runtime 接线 10 项 + onboard 92 项 + race 10 项 = 112 passed；canonical **host 838/1 skip、lite2 401/8 skip、覆盖 76%、exit 0**；未冻结、未部署；RACE 保持 custom 跟踪，Nav2 出口另议；paused 不得自动恢复；终点需外部 confirm + 静止 + 回执 ack，未生成回执的 ack 被拒绝 |
| C9a | 赛道离线回放 | d9 | `navigation_benchmark/race_mission_replay.py`、`navigation_benchmark/race_runtime_replay.py`、`docs/acceptance/evidence/race_mission_20261123/` | mock **12/12 PASS**；端到端 **6/6 PASS**（准入→waiting_for_map→首目标→finishing→RACE_FINISH→3 拍静止→finish_pending→RACE_ACK→succeeded）；历史 `manual_05mps_20261114` 209 帧（178 有效/31 定位无效/7 地图无效）全按 waiting/driving 处理；输入失效 runtime 先 paused，**V1 需显式 RESUME**；宽拐角保留预期 fail-closed |
| C10 | 赛事三条约束（2026-11-23 用户提供） | 30 记录，全员遵守 | 本板 + `memory/project_airace_competition_constraints.md` | ①训练场景 H 为**地面圆形字母标记**（`ASSET_Marker_START/FINISH`），延用正式赛场，可作相机辅助线索；AprilTag 仅在赛场允许贴标时可用，未确认。②线上仿真不改障碍**尺寸**（尺寸类参数可迁移），线下为**全新布局**（布局/拓扑结论一律 NEEDS-HW，线上回放不能证明线下可行）。③正式**信号接口与随机参数**待企业赛通知：`RACE_FINISH/RACE_ACK` 只是内部 mock 语义，不得当协议字段；终点区域坐标与路线必须由现场/接口给出，禁止内置固定航点 |

### 部署分工（2026-11-22，用户要求两人同时部署）

- **d9 主部署**：octomap 构建/重启建图、host 侧文件（`node.py`/`base.py`/`config.json`/`web/*`）、桥重启、onboard/web-console 重启、Nav2 容器/relay、systemd、S1–S4 取证。
- **2b 并行**：只落桥侧两文件（`onboard/transport.py`、`hardware/lite2_live.py`）+ 独立哈希/进程核对；**不重启服务、不写 host 文件、不碰 docker/systemd**。
- **串行规则**：写/重启前发 `DEPLOY-LOCK <owner> step=<...>`；同一时刻只允许一个持有者；2b 发 `FILES-READY bridge` 后 d9 才重启桥；d9 发 `BRIDGE-RESTARTED` 后 2b 才做只读复核。
- **硬约束**：桥未确认 v4（hash+lstart+`execution.limits=3.0/3.0/3.0`+`motion_accel_default` 0 次）前，任何运动（含低速短程/八字）都不做。
- **进展**：2b 已发 `FILES-READY bridge`（`transport.py 30c5be4a…`、`lite2_live.py b7b29921…`，source 两处 + `/home/ysc/airace_deployment_20261114/hardware/` 三处 sha256 一致，未重启服务）；等 d9 确认 systemd `ExecStart/WorkingDirectory` 后重启桥。

### 当前 FREEZE

`FREEZE-C1C2-20261122-4`（supersedes -3；地图周期重建 + 加速度 v4 + 速度调参；**待 e0 复核**）：
- 地图：`OctomapServer.cpp 5088f911…`、`OctomapServer.h 8f60baea…`、`OctomapServer.cfg 89ab8fc9…`
- 加速度/出口：`transport.py 30c5be4a…`、`lite2_live.py b7b29921…`、`node.py a8cfc723…`、`transports/base.py 2404eb9b…`
- 配置/前端：`config.json 4652f3c4…`、`web/app.js aed63526…`、`web/index.html 8bcc5177…`
- 测试：`lite2_sim/tests/test_motion_accel_limits.py 47e66938…`、`host_ui/tests/test_limit_unity.py 7134484f…`、`host_ui/tests/test_deployment_sources.py 572ce019…`、`host_ui/tests/test_bridge_session.py 8c87cd8a…`、`host_ui/tests/test_bridge_obstacle_guard.py 4196f645…`、`host_ui/tests/test_first_motion_profile.py ec107bfd…`
- 未变：`nav2_suggestion c4e76183…`、`onboard/transport` 的 ingress 段 `e771955c…`（`transport.py` 整体哈希已变，以本冻结为准）、`shadow_params f8eab0a2…`、`cmd_vel_relay 7698afa2…`、`execution_guard b8644492…`、`onboard_ros_ingress 1e958810…`、`runtime f0e9d2c9…`、`config.py c353f3b3…`
- 离线结果：单点 canonical **host_ui 838 passed / 1 skipped，lite2_sim 381 passed / 8 skipped，覆盖率 75%，退出 0**；前端 4 passed；`test_limit_unity`/`test_deployment_sources`/桥 accel 定向 100 passed。
- **e0 复核 PASS（绑定 `FREEZE-C1C2-20261122-4`，OFFLINE-ONLY，3 条件）**：15/15 哈希一致（含 vendor C++）；C6 机制正确、动态重配置不会覆盖非默认值；C7 加速度已从 `obstacle_calibration` 完全移出，旧“加速度住在障碍标定”遗留项**闭合**。条件：①补一次 `catkin build octomap_server` 结果（C++ 仅静态类型复核）；②冻结行测试路径已更正为 `host_ui/tests/…`；③首轮观察限幅棘轮。**skip 已核**：C6/C7 关键测试 102 passed / 0 skip；canonical 9 个 skip 均为 Linux/WSL 启动器与历史遥测，不涉及本轮改动。
- **旧桥 accel 静默抬高（e0，OFFLINE-ONLY，硬约束）**：v4 host 每帧带 `0.6/1.0`，但旧桥忽略新字段，回落 `MAX_*_ACCEL=3.0`；UI 显示 0.6、桥实际 3.0。**桥未确认 v4（hash b7b29921… + lstart 晚于 mtime + `execution.limits=3.0/3.0/3.0`）之前，禁止任何运动，含低速短程与八字。** `motion_accel_default` 只在 v4 缺字段时出现；桥重启→新 host 启动窗口内出现 1 次属旧 host 预期，**新 web-console/onboard 全起后不得再有新 occurrence**。
- **限幅棘轮风险（e0，OFFLINE-ONLY，不是 ROLLBACK）**：`_apply_execution_limits` 只接受桥上报的更小值，写回 config 后再经 `_refresh_motion_config` 回灌 transport；若桥某次上报偏小，UI 抬高 `max_forward/max_reverse/max_yaw` 会在下一 tick 被静默压回。**30 s 判据**：UI 抬高后立即读 config，等 ≥2 tick 再读；回落即坐实。首轮若速度莫名低于档位，先查这条，不要先查 nav2。当前 v4 桥上报 3.0，预计不触发。
- **S3 `max_reverse=1.0` 根因（2026-11-22）**：不是桥、不是棘轮；`config.py:322-323` 启动时把 `limits.max_reverse_m_s` 钳到 `first_motion.max_forward_m_s`。web-console 00:56:53 启动时该字段还是 1.0（合并前），文件随后改 3.0 但运行对象不重算。**只重启 web-console**（重启前确认文件 `first_motion.max_forward=3.0`）即可恢复 3.0/3.0/3.0；不需再重启桥。`config.py` 这处隐式耦合的注释记为 v5 文档项。
- **运行配置差异**：d9 合并时保留旧 teleop 0.84/0.85（冻结为 0.5/0.5），按“运行配置差异”记录，不判失败；不为它再改文件。
- **定位不可用事件（2026-11-22）**：nav-stack/ingress 重启后 hdl 静止不产生关键帧 ⇒ `/hdl_graph_slam/odom2pub` 零帧 ⇒ `map_correction_reason=original_graph_correction_missing` ⇒ `exact_tf=false`、`localization.valid=false`；不是 /odom 断流、不是 graph_active 回退、不是 Nav2/桥。修复：确认零帧后干净重启建图栈（hdl/map2odom/octomap），当前地图重建；重启后看 `odom2pub>0` + `map_correction_valid` + `exact_tf=true`。v5 设计项：map2odom 10 Hz 重播最近变换或 ingress 有界 grace（需操作员定）。
- **v5 待办（不属本轮，部署后由 2b/30 定）**：桥在 startup/prepare 一次性公告 accel 来源与数值（如 `per_command=0.6/1.0, fallback=3.0/3.0`），把“桥到底用哪个 accel”从旁证推理变成一行正向日志；本轮仍以三项同立 + `motion_accel_default` 出现即停为判据。
- **残影判读（e0 + vendor 静态分析）**：周期重建只修“3D 已清、2D 仍 100”。若 `/projected_map/header` stamp 在推进、但残影列在 `/octomap_server/octomap_point_cloud_centers` 仍有点，属 3D 概率地图无时间衰减的正常保守行为，不是重建无效；走射线覆盖/衰减层，**不要接 `keyframe_rebuild_publisher`**（会与 octomap_server 形成双发布者）。
- **地图 A/B**：若现场要区分“2D 投影残留”与“3D octree 未清”，可临时 `rosrun dynamic_reconfigure dynparam set /octomap_server incremental_2D_projection false`（现有二进制支持，无需重建）；消失→投影层，仍在→3D/遮挡。**不得在运动中用此 A/B 代替物理急停。**
- **动态层时间域（e0，OFFLINE-ONLY）**：`dynamic_obstacle_layer.py` 在 `stamp > received_at`（lidar 2026 vs Xavier 2018）时 100% 拒绝且无日志；动态层输入是原始 `/rslidar_points`，底图是 `/filtered_points` 生成的 `/projected_map`，两者语义不一致。现场若启用动态层，先量 `/rslidar_points/header`、墙钟、`/use_sim_time`、`/p5_dynamic_map` 频率；当前 `/projected_map` 场景不以此解释残影。
- **v4 已落地**：`limits.*` 是加速度唯一来源；`obstacle_calibration` 只留包络，旧 accel 字段不再生效；部署后需重启桥与 web-console。
- **MapOdom 仍 shadow**：首轮实机靠低速 + 物理急停。

### 现场取证口径（2026-11-22）

- 机载 RTC 停在 2018：**wall 时间戳不能跨源比较/排序**。所有跨源排序用 `*_monotonic_s` 或采样序号；对外部口述时刻记“相对首个 tick 的秒数”。
- 每个门禁触发（`nav2_suggestion_stale` / `nav2_goal_rejected`）需 **before/after 两份完整 status 快照**，不能只有事件列表。
- `safety.output` 归零要同时给**决策值**与 **transport 实际下发**（`last_stop` 整块 + `execution` 块）；`sdk_stop_confirmed` 仍 OPEN，“发了 0”≠“厂商确认停”。
- `map_correction_stale` 在静止期是预期告警，**不是故障、不重跑**。

## 4. 哈希基准（会被冻结值取代）

- `nav2_suggestion.py` 在 20:39:49 被改写，早先的 `bfcc3d4b…` 已作废；
- 当前本地：`nav2_suggestion.py c4e76183…`、`runtime.py 70618a5d…`、`cmd_vel_relay.py 9b5124d8…`；
- 部署只认 owner 的 `FREEZE` 行，不认聊天里转发的旧值。

## 5. 冲突处置

- 发现别人正在写的文件：停止，发消息，不覆盖。
- 发现哈希不一致：先判断是否并发编辑，再决定“等待冻结”或“重新取基准”；不得当缺陷追。
- 现场窗口（机器通电、有人、有急停）期间：源码默认全冻结；任何改动先经大总管确认窗口。

## 6. 决定台账（决定人 + 原话）

| 决定 | 决定人/来源 | 原话或依据 | 状态 |
| --- | --- | --- | --- |
| 速度/角速度/加速度硬范围 0–3，写进前端 | 用户（30 会话） | “速度调到0-3m包括加速度和角速度，所有地方都统一，并且写到前端里面” | 已实现 host 侧；2b nav2/桥侧已并入 FREEZE |
| 动态过期格落 unknown、`allow_unknown` 保持 true | 用户（30 会话） | 对“选 1/2/3”答复：“2” | 行为选择；风险处置未代签 |
| 动态风险保持现状、交现场操作员 | 用户（e0 会话） | “先保持现状，交现场操作员” | 现场启用时判断；当前 C1 配置下 N/A-with-trigger |
| 直接实机 Nav2、跳过 shadow | 用户（30 会话） | “我想直接实机部署nav2，不用shadow” | 暂缓，等 C1 复核 |
| 先做解耦与 costmap 再上机 | 用户（e0 会话） | “先把解耦和 costmap 参数做完再上机” | 当前执行顺序 |
| 首轮 0.3 m / 0.3 m/s 单次 GOTO | 用户（2b 会话直接授权） | “授权 0.3 m 首轮”；急停+监护人+空旷已确认 | **执行中**；单次授权，不自动扩展到 1 m |
| 部署时立即重启桥（v4） | **用户（30 会话，2026-11-22）选 B** | 旧桥上报 2.0/0.5/2.0，新配置 3.0/3.0/3.0；选“现在部署并重启桥（推荐）”，接受 basic=8 后现场恢复 | 已下 GO；恢复由用户本人执行 |
| 移除 `AIRACE_DEBUG_PROFILE=first_motion` 并重启桥 | **用户（30 会话，2026-11-22）** | 桥单元残留 first_motion 会强制 1.0/0.5/0.5，3.0 判据不可能成立；用户选“移除并重启桥（推荐）” | 执行中；重启后 basic=8 由用户恢复 |
| reverse=1.0 未修完即上机测试 | **用户（30 会话，2026-11-22）** | “那就不用管了，我要直接上机测试”；桥 v4 已确认，reverse 1.0 方向更保守，不影响 0.3 m 首轮 | 接受；只做 0.3 m/≤0.3 m/s；Nav2 需先切 motion_source |
| 明确要测 Nav2，不是 custom | **用户（30 会话，2026-11-22）** | “我要nav2” | d9 切 `motion_source=nav2` + `nav2_motion.enabled=true`，只重启 web-console |
| 本轮接受 reverse=1.0（磁盘+运行时） | **用户（30 会话，2026-11-22）** | “那就不用管了，我要直接上机测试” | 保守方向，不阻塞 0.3 m；测试后用 `set_limits`/字段回 3.0 并重启 web-console，桥不动 |
| `local track_unknown_space` 回 true | 2b（v2 修正） | 与用户答复“2”一致；false 会把未知当自由 | 已冻结 v2 |
| map 校正“当前年龄”是否必须新鲜 | **用户（30 会话）选 A** | 对 A/B/C 答复：“A”——保持现状，超过 8 s 只做慢告警，不判 invalid；v3 加 `map_correction_currently_fresh` 诊断字段 | 已决；不参与运动门禁 |
| **T4 授权扩为单次 GOTO ≥10 m、速度以客户端限速为准** | **用户（总管会话，2026-11-23 现场裁决）** | “扩权到10m以外，速度不限制，以客户端限速为准”；同轮确认 0.4 rad/s 事件“看到了转动/移动” | **已决立即生效**；物理急停+监护人+单客户端+输入门禁（basic=6/armed/loc valid/depth_age<0.3 s）不变；中止线=1.5×UI 档位、方向异常、位姿跳变、通信断、监护人喊停 |

## 7. 参数盲区（需写进 runbook，不是脚注）

- `min_obstacle_height: -0.27`（地面约 -0.37）⇒ 高于地面不足约 0.10 m 的线缆/门槛/低箱体不进 local 障碍层；需 d9 按雷达安装高度实测后重定。
- 若 local `track_unknown_space: false` 保留 ⇒ 未知格按自由处理，近场“低矮”与“未见”两类目标同时乐观；兜底只剩低速 + 物理急停（障碍门禁仍关闭）。
- 根因措辞：在 d9 采到每次翻转的 `localization.reason` 实际字符串前，不写“根因已定位”；当前 `read_until` 频率/keyframe 两种说法互斥，待数据裁决。

## 8. 用户实机执行清单（首轮 0.3 m）

**执行人：用户本人。助手只提供要求，不代跑、不派发。**

前置（缺一不动）：
1. v3 部署完成，`FREEZE-C1C2-20261122-3` 哈希在机器人侧核对一致；web-console/ingress/桥已重启。
2. `motion_source=custom`、`nav2_motion.enabled=false`；**确认 `AIRACE_DEBUG_PROFILE` 不是 `first_motion`**（调试档会把上限压到 1.0/0.5，导致误归因）。
3. 机器人站起/使能前状态正常；深度/激光/地图/定位新鲜；**发目标前记一次 `map_correction_age_s` / `map_correction_currently_fresh` 基线**（静止期多半陈旧/False，留基线才能区分运动引起的变化）。
4. 现场：物理急停在手、监护人、空旷 ≥2 m；8720 只保留你自己的一个 WS 客户端。

步骤：
1. 记录基线 status（相对秒）；确认安全输出为 0、无任务。
2. 零速自检：不 arm → arm 不给目标（`safety.output` 恒 0、无下发、`last_stop` 未写）→ 急停一次（`paused_reason=estop`、nav2 建议不再消费）。
3. 切 `motion_source=nav2` + `nav2_motion.enabled=true`，重启 web-console。**此时只确认** `nav2.connected=true`、`last_error` 为空、`rejected` 不增长；`seq/age_s` 要等发目标后才有意义，不要提前判失败。
4. 提交 0.3 m GOTO（≤0.3 m/s）；前 2 s 位姿可能基于陈旧校正，手不离急停。
5. 到达/停止后：确认 `safety.output=0`，disarm，恢复 `motion_source=custom`。

**中止判据只看运动与状态，不看事件码**（任一）：
- 非预期运动：实测线速度 > **1.5 × 本轮命令档位（0.3 m/s）= 0.45 m/s**，或位移 > **0.5 m**（命令 0.3 m）。
- 位姿单拍跳变 > **0.3 m** 或 > **15°**（pose_gate 判据）。
- `safety.output != 0` 而导航已取消/急停已按下（该停没停）。
- 通信断开、机器侧 `paused_reason=estop`、监护人喊停。

**记录并继续，不要中止**：`nav2_suggestion_stale`、`nav2_goal_rejected`、`nav2_result_expired`、`nav2_transport_event`、`map_correction_stale`——这些是待判定证据；只有 `estop`/`joystick_takeover` 例外。事后由 e0 判定是否预期。

首轮只回答一个问题：**nav2 建议进来后，机器人是否按预期移动 ≤0.3 m 并停下。** `nav2_goal_rejected` 不在 live 首轮制造，改为 `motion_source=custom`（机器人不动）或离线触发；`nav2_suggestion_stale` 可选在 0.3 m 内停 relay 取得（需现场同意），不是首轮必需。

记录（交 e0）：相对秒起止、**本轮命令档位（0.3 m/s）**、`motion_source` 切换时刻、**每个阶段的 `nav2` 整块 status**（messages/rejected/last_seq/age_s/last_error）、`runtime.readiness`、status/tasks JSONL、事件摘要、`last_stop` 整块 + `execution` 块；`sdk_stop_confirmed` 单独列 OPEN/CLOSED。**不要用 wall 时间跨源排序；不做第二次 GOTO，除非用户再次授权。**