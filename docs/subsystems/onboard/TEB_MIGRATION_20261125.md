# TEB 导航框架迁移报告（第一批）

- 日期：2026-11-25
- 依据：[原有与TEB目标架构双图](diagrams/原有与TEB目标架构双图_20261125.html) · [TEB迁移架构对比图](diagrams/TEB迁移架构对比图_20261125.html) · 用户 2026-11-25 执行计划（未知地图出发、TEB 只替换局部规划器）
- 状态：**第一批已部署到 Xavier（不启动自主运动）**。真机低速验收仍属 NEEDS-HW，由用户本人执行。

> **机载执行更新**：TEB 是唯一的自主导航后端。GOTO、START、RACE 和探索短程目标均通过 move_base；目标成功由当前 action 确认。旧 nav.motion_source 和 teb_motion.enabled 配置会被忽略，网页已移除后端切换。部署入口 airace-nav-stack 自动启动 TEB，若覆盖配置或 socket 路径，请在两个服务共享的 /etc/airace/nav.env 设置 LITE2_CONFIG 或 AIRACE_TEB_EXPORT_SOCK。以下内容为早期迁移记录，其 custom 回退步骤已失效。当前修改尚待 Xavier 实机验收。

> **TEB 唯一的口径范围**：上面那句"唯一"描述的是默认 `LITE2_PLANNER_BACKEND=teb` 的部署档。工作树里另有一条未部署的 CMU `local_planner`/`pathFollower` 备选轨道，走同一个 Unix socket 与同一套 SafetyCore 门禁，靠 `LITE2_PLANNER_BACKEND=cmu` / `LITE2_MAPPING_BACKEND=cmu` 才启用；默认值未变。详见 [CMU 导航轨 2026-11-29](CMU_NAVIGATION_TRACK_20261129.md)。

## 1. 阶段 0 事实（机器人与仓库核对）

| 事实 | 结论 | 等级 |
| --- | --- | --- |
| Xavier 是否已装 TEB | `/opt/ros/melodic` 已装 `teb_local_planner 0.8.4`（plugin XML 生效），`move_base`、`global_planner`、`costmap_converter`、`mbf_*`、`interactive_markers`、`spatio_temporal_voxel_layer`、`navigation` 均在 | VERIFIED（2026-11-25 远端只读探测 + 空转加载） |
| 仓库 vendor TEB 源码 | 原 `ros1_ws/src/vendor/Lite3_Navigation/teb_local_planner`（0.9.1，**未使用、未改动**）已于 2026-11-29 随该 vendor 树一起删除；机上运行 apt 0.8.4，参数按其语义写。本仓库 TEB 配置自 `lite2_sim/hardware/teb/` 起，不再依赖 vendor | VERIFIED（版本文件）/ 路径变更 OFFLINE-ONLY（未上机复验） |
| `sob_layer` | 机上任何工作区都没有该包（jueying 工作区也没有）。vendor costmap 配置引用 `sob_layer::SobLayer`，move_base 一旦加载会失败 | VERIFIED（rospack 报 not found） |
| 当前实际话题 | `/odom`、`/projected_map`、`/rslidar_points`、`/tf` 均有；`/cmd_vel` 迁移前不存在 | VERIFIED（rostopic list/info） |
| Melodic StaticLayer `map_topic` | 支持（`libcostmap_2d.so` 含该参数名；`roslaunch --dump-params` 解析出 `/move_base/global_costmap/static_layer/map_topic: /projected_map`） | VERIFIED |
| 现场部署版本 | 比本地仓库旧（runtime 少 RACE/终点 H/keepalive 修复；host_ui/config.json 有现场调参）。本次部署以本地仓库为基线，**现场 config.json 的调参值逐项保留**，只就地插入 `teb_motion` | VERIFIED（哈希对比） |

## 2. 改动清单

### 2.0 第二批（2026-11-25 晚，阶段 3/4/5/6 收口）

- **阶段 3 已知自由口径**：`nav.teb_requires_known_free`（默认 true，仅 TEB 模式生效）→ `_navigation_config` 强制 `allow_unknown=false`（目标准入/到达状态机）、`_explorer_config` 对 frontier 选点与预览同样用已知自由；custom 模式保持历史语义。注意显式设为 false 只放开运行时准入/选点，`global_planner_params.yaml` 的 `allow_unknown=false` 仍需同步改才能真走未知（配置注释已写明）。本次全量回归首轮发现两份声明配置缺该键（schema 测试按 DEFAULTS 键集合严格比对），已补入 `host_ui/config.json` 与 `config.example.json` 后复绿。新增 `lite2_sim/tests/test_teb_goal_admission.py`（未知格目标在 teb 下拒绝、custom 下放行、显式关闭开关）。
- **对抗审查修正（2026-11-25，3 维度只读代理 + 逐条反驳验证）**：
  - **START 探索不接管 TEB 建议**（真实缺陷）：`_nav2_active/_fault/_nav2_result_fault` 原来只认运行中的 GOTO，frontier 目标虽已发给 move_base，但 TEB 建议/过期/拒绝门禁全部不生效 → 已扩到 `("GOTO","START")`。
  - **yaw 度/弧度混用**（真实缺陷）：任务层 `yaw_deg` 原样进入建议通道，适配器按弧度构造四元数 → `HostNode.set_goal` 与 `_forward_external_goal` 统一做 `math.radians` 转换；新增 yaw=90° 回归测试。
  - **measured_angular 取错字段**（真实缺陷）：`Frame.velocity_body[1]` 是机体系横移线速度，不是 yaw rate → `planner_feedback.measured_angular_rad_s` 如实报 `None`，等反馈协议携带 yaw rate 再填。
  - **导航结束事件码漏改**（结构维度，真实缺陷）：`elif not nav_active` 分支仍硬编码 `nav2_control_source` → 改为按实际来源命名，并加回归断言。
  - 审查代理写入仓库的探针目录 `tmp_verify_nav2/` 已移到 `tmp/review_probes_20261125/`（gitignored）；架构边界测试复验通过。
  - **残余风险**：安全维度代理运行 16 分钟未收尾，按预设上限停止，该维度**未完成**——下一窗口补跑。
- **阶段 5 反馈闭环**：`transport.last_sent` 记录真实下发帧（keepalive 不覆盖）；运行时 snapshot 新增 `planner_feedback`（command_id/task_id/source/suggestion_source/created/expires/requested/sent/measured/stop_confirmed/zero_reason/state/fault）与 `motion_source`；状态机 ESTOP/RECOVERY_REQUIRED/STOPPING/TEB_BLOCKED/FRONTIER_RESELECTING/DEGRADED/STOP_CONFIRMED/RUNNING/IDLE 在 tick 中派生并写 `motion_state` 事件（只读，不参与门禁）。新增 `lite2_sim/tests/test_planner_feedback.py`。
- **阶段 4 地图分层边界（文档 + 配置守卫）**：结构层=octomap `/projected_map`（TTL 锁）；局部动态层=局部代价地图 stvl（decay 8 s），只进 TEB 障碍项，**不写回结构地图**；探索状态仍由运行时掌握。新增 `lite2_sim/tests/test_teb_stack_config.py` 锁住：全局 static_layer 订阅 `/projected_map`、局部图层不含 static_layer、TEB 低速档与 0.8.4 边界、恢复行为关闭。
- **阶段 6 缺项**：新增上述三个测试文件（14 passed），覆盖 TEB 参数加载/未知不可通行/frontier 已知自由/限幅/超时回零/反馈状态。仍缺：动态障碍在线重规划、move_base 失败→frontier 重试的现场证据（NEEDS-HW）。

### 2.1 运行时（本地仓库 → 已部署）

- `lite2_sim/onboard/runtime.py`：`nav.motion_source` 接受 `teb`；`_setup_nav2_source` 按来源选 `teb_motion` 配置、按来源生成事件/故障码（`teb_suggestion_stale`、`teb_goal_rejected`、`teb_motion_source` 等）；结果门禁与 stale 判定复用既有实现。探索（frontier）目标走 `nav.accept_goal` 时补发到建议通道（`_forward_external_goal`，socket I/O 在 `_lock` 外），否则 TEB 模式下 frontier 只有本机规划没有 move_base 动作。
- `host_ui/app/node.py`：GOTO 目标在 `nav2`/`teb` 两种来源下都下发到建议通道（`teb:<message>` 前缀）；来源切换事件按实际来源命名。
- `host_ui/app/config.py`：`DEFAULTS` 增加 `teb_motion`（enabled=false、socket、stale/fresh/grace 与 nav2 同语义），归一化对 `nav2_motion`/`teb_motion` 共用一套钳制。
- `lite2_sim/onboard/nav2_suggestion.py`：TEB 复用其协议客户端。**2026-11-25 用户决定下线 Nav2 影子轨道**后，该模块由 dd 会话改名为 `planner_suggestion.py`（类 `PlannerSuggestion`），runtime 收敛为单一 `external_source`；`/api/status` 的 `nav2` 键改为 `external_planner`，故障码/事件码只保留 `teb_*`，环境变量只认 `AIRACE_TEB_EXPORT_SOCK`。现场 `config.json` 若仍带 `nav2_motion` 不会报错但不再生效。

### 2.2 TEB 栈（新增，`lite2_sim/hardware/teb/`）

| 文件 | 要点 |
| --- | --- |
| `move_base_teb.launch` | 只起 `move_base`；配置目录取 `AIRACE_SOURCE_ROOT`；`map` remap 到 `/projected_map`；**`cmd_vel` remap 到 `/airace/teb/cmd_vel`**（2026-11-25 15:26 第三方写入，非 dd/a2 会话；适配器订阅已同步，厂商 `/cmd_vel` 不被占用） |
| `move_base_params.yaml` | GlobalPlanner + TebLocalPlannerROS，planner 1 Hz / controller 10 Hz；**恢复行为关闭**（vendor 的 recovery 引用不存在的 stvl 全局层，且 rotate/twist 会额外注入速度） |
| `global_costmap_params.yaml` | static_layer 订阅**在线** `/projected_map`（非赛前地图），`track_unknown_space: true`、trinary；inflation_layer |
| `local_costmap_params.yaml` | 10×10 rolling，stvl 障碍层（`/rslidar_points`，decay 8 s）+ inflation |
| `global_planner_params.yaml` | `allow_unknown: false`（未知不当作自由通道）；**`use_dijkstra: false`（A*，2026-11-25 15:27 第三方写入，测试同步）** |
| `teb_local_planner_params.yaml` | 0.8.4 兼容低速档：0.35 m/s / 0.25 rad/s，acc 0.4/0.6，min_obstacle_dist 0.30、inflation 0.45、`include_costmap_obstacles: true`；`penalty_epsilon: 0.05`（空转测试发现 0.15 ≥ 倒车 0.10 会得到负边界，已修正复验） |
| `run_teb_navigation.sh` | 手动启动 move_base + 适配器（python2）；socket 路径经 ROS 私有参数重映射 `_socket_path:=` 传入（适配器不解析 `--socket`，协作复核发现后已修正并实测覆盖生效）；不设 systemd，不自启 |

### 2.3 适配器（由协作会话 a2 实现，总管已审）

`lite2_sim/hardware/teb_cmd_vel_adapter.py`：Unix socket **服务端**（`/dev/shm/airace-teb.sock`，listen(1)，0600）；runtime→`goal/cancel`→move_base action；`/cmd_vel`→JSON 行 `cmd_vel`；限幅 [-0.10, 0.35] / ±0.25，非有限丢弃，seq 严格递增；**只订阅 /cmd_vel，无任何 Publisher，不碰控制 socket/SDK**。静默不发帧，由运行时 `teb_suggestion_stale` 回零并暂停（fail-closed）。

### 2.4 第三批（2026-11-25 晚，本批为"统一 TEB 执行 + 停滞诊断"）

本批目标：保留 `unified_frontier_v1` 选点，执行侧只保留 TEB；删除探步/起点脱离对 TEB 建议的二次限幅，补齐目标归属、适配器状态帧和停滞链。**未启动任何实机运动。**

- **执行来源**：`OnboardNode._apply_navigation_suggestion` 在 execute 模式只消费 TEB 建议；探针/起点脱离不再叠加 ±0.10/0.12/0.20 的速度/角速度钳制（那是第三套未声明的速度判定）。`_update_navigation` 在 execute 模式继续返回 None；`shadow` 模式保留的 `PointNavigator.update` 仅作离线评估夹具，标记为 `shadow_eval`，生产执行不可达。
- **目标归属**：`_external_result_fault` 增加防御性 goal_id 复核；适配器/客户端已按当前 `goal_id` 过滤，旧目标的迟到结果只记 `teb_result_late`，不取消或暂停新目标。
- **适配器状态帧**：`teb_cmd_vel_adapter.py` 新增 `{"type":"status"}` 诊断帧（`state/age_s/cmd_frames/goal_id`），在 `SENT`、`ACTIVE`、`CANCELLED`、终态以及每秒定时发送；不携带速度、不武装看门狗。`PlannerSuggestion` 只保存 `last_status` 供诊断，不参与门禁。
- **等待与停滞诊断**：
  - `teb_goal_waiting`：目标已接收但 ≥3 s 未发布速度建议（仍在 `goal_grace_s` 内），每目标一次。
  - `planner_feedback.teb`：建议线/角速度、age、seq、goal_id、`last_goal_age_s`、`waiting`、适配器 `last_status`。
  - `teb_stagnation`：TEB 持续非零建议但实测位移/转向不足（`stagnation_s` 默认 5 s、`stagnation_disp_m` 0.05 m、转向 10°），事件携带 `chain`：TEB 建议→SafetyCore 裁决→桥 `last_sent`/`last_stop`→实测位姿。
  - `teb_no_motion_stop`：同一停滞持续 `stagnation_stop_s`（默认 15 s，0=关闭）后停车并暂停任务，reason=`teb_no_motion`。
- **配置**：`nav.motion_source` 与 `teb_motion.enabled` 现在会在 normalize 时向 stderr 告警"已废弃并被忽略"（不再静默 pop）；新增 `teb_motion.stagnation_s/stagnation_disp_m/stagnation_stop_s`。仓库 `host_ui/config.json` 的 `goal_grace_s` 由 3.0 改为 0.0（自动 `max(6.0, 连接宽限)`）：现场 3 s 宽限对 move_base 首次规划可能过短，会直接进入 `teb_suggestion_stale` 暂停；**现场 config.json 仍以机器人持有值为准，部署时需同步该键并记录**。
- **状态口径**：`/api/status` 新增 `navigation={backend,goal_selector,goal_id,mode,backend_state}`；`motion_source` 在 execute 为 `teb`、shadow 为 `shadow_eval`（不再出现 `custom`）。`goal_selector` 在探索态显示 `unified_frontier_v1`，普通 GOTO 显示 `operator`。
- **离线验证**：新增/更新定向测试覆盖：旧目标迟到结果、探针/起点脱离不改 TEB 建议、停滞事件与停车、状态帧 goal_id 过滤、配置旧键告警。canonical `python scripts/test_offline.py`：host_ui **844 passed / 1 skipped / 1 deselected**、lite2_sim **454 passed / 9 skipped**、performance 1 passed、前端五项通过、覆盖率 **76%**、ruff 绿。

### 2.5 第四批（2026-11-28，到点竞态与不同 H 门控）

本批为本地提交（`1103b3c` / `c78161e` / `c3870f6` / `7eb113a` / `8512f1d`），**未部署**；全部证据为 OFFLINE-ONLY。

- **根因（到点竞态）**：TEB 到点正常停发速度后，move_base action result 晚于 `fresh_s=0.20 s` 窗口到达；`poll()` 先返回 None 触发 `teb_suggestion_stale`，迟到的终态 status/result 被丢弃，任务被误暂停。
- **适配器**：`status` 帧新增可选 `cmd_vel_age_s`/`goal_age_s`/`final`（未传值时旧帧形状逐字节不变）；`action_done` 改为先 `send_result`、再发 `final=True` 终态 status（`CANCELLED` 也带 `final=True`），保证运行时武装完成宽限时 result 已在线上。仍保持 Python 2.7 语法（仅静态审阅，未在 py2 实机运行）。
- **客户端/配置**：新增 `teb_motion.result_grace_s`（DEFAULTS 0=自动 `min(2.0, max(1.0, 3×stale_s))`，钳制 0–10；两份已检入配置取 `1.0`）。收到到点终态 status 且 `cmd_frames>0`、尚未收到 result 时武装宽限；宽限内 `poll()` 返回 `result_waiting` 零建议，迟到 result 清宽限，晚到终态不得重新武装。**`stale_s=0.3` 与桥侧停车底线不变。**
- **事件与状态**：`teb_result_grace`（宽限内等待）、`teb_stop_settle`（每目标一次）、`teb_completion_timeout`（宽限到期仍无 result，随后按 stale 停车/暂停）；`planner_feedback.teb` 增加 `result_pending`/`result_grace_remaining_s`；stale 详情追加 `cmd_vel_age_s`。
- **不同 H 早停保护（P0-c）**：新增 `explore.finish_region_min_goals`（默认 1，0=关闭，钳制 0–50；未达目标数时 `_tick_finish_region` 继续正常探索，事件 `finish_region_not_armed`，不做"地图完成自动放行"）；`onboard.finish_marker` 新增 `min_goals`/`min_distance_m`/`finish_region_margin_m`/`require_image_valid`/`require_localization`，`_observe_finish_marker` 按 image→localization→pose→goals→区域/距离顺序门控，被拦时清空命中并记 `finish_marker_gated`（reason=image/localization/no_pose/no_goals/too_close/outside_region，每 5 s 最多一次）。
- **目标失败诊断（P1-b）**：探索目标失败事件附 `goal_diagnosis`（`nav.last_goal_diagnosis`：`inflation_radius_m`/`inflation_sources`/地图 hash/identity）与 `inflate_m`/`allow_unknown`/`map_revision`；共享核心下发失败新增 `shared_frontier_goal_failed` 事件。只读，不参与门禁。
- **窄通道（P1-a）**：`nav.inflate_m < 0.372`（机身 0.60×0.44 m 外接半径 sqrt(0.30²+0.22²)）时 normalize 追加告警；`config.example.json` 的 `nav.inflate_m` 0.3 → 0.45；默认值与钳制不变，TEB `inflation_dist`/`min_obstacle_dist`/footprint 本批未动。**（2026-11-29 部分推翻：告警阈值 0.372 保留不变，但默认值改为 0.30，`config.json`/`config.example.json` 同步，即接受启动即告警；本条"0.3 → 0.45"仅是历史记录，不再是现行口径，见 [部署清单](../../operations/deployment-checklist.md)。）**
- **部署注意**：适配器/运行时/配置需配套部署，**不要与共用工作树里的在建改动混装**（按提交逐文件 sha256 取文件）；首次上线 `result_grace_s=1.0`；若仍到点 stale，先看 `cmd_vel_age_s`，不要放大 `stale_s`；回滚 = 代码回退部署前 tag + 配置恢复 `nav.inflate_m`（11-25 至 11-28 为 `0.45`，2026-11-29 起仓库默认为 `0.30`）并删除新键。
- **离线验证（OFFLINE-ONLY）**：`8512f1d` 提交全量回归 lite2_sim **853 passed / 1 skipped**、host_ui **486 passed / 12 skipped / 5 subtests**、performance 1 passed、前端 6 项全过、ruff 绿，合计 **1340 passed / 13 skipped**。真机到点、不同 H 与窄通道仍为 NEEDS-HW。

## 3. 安全边界（本次保持不变的）

1. 运行时仍是唯一速度 owner：TEB 只产生"建议"，经 SafetyCore、租约、`OnboardExecutionTransport`、桥侧 `execution_guard` 才输出。
2. 未启动任何自主运动；`nav.motion_source` 部署值仍为 `custom`，`teb_motion.enabled=true` 只是把通道准备好，单键可切换/回退。
3. 未改动厂商 UDP 协议、固件接口、桥运行目录（`/home/ysc/airace_deployment_20261114/hardware/` 未触碰）；`/source` 里的 `lite2_live.py` 副本虽同步，但桥进程未重启。
4. 未加载赛前静态地图；全局代价地图来源是 octomap 在线 `/projected_map`。

## 4. 部署记录（2026-11-25，Xavier 192.168.1.103）

- 回退基线：远端 `/home/ysc/airace_p6_onboard/backup_pre_teb_20261125.tar.gz`（1.3 MB，含 source 代码，不含 venv/onboard_data）；本地 `F:\airace_archive\20261125_pre_teb\`（git 补丁 + 现场快照 + 拉取清单）。
- 上传 73 个文件（`lite2_sim/onboard`、`navigation_core`、`host_ui/app`、TEB 配置/launch/脚本、适配器、`config.json` 就地插入 `teb_motion`），逐文件 sha256 校验 **0 偏差**。
- 机器人侧验证：
  - `python2 -m py_compile teb_cmd_vel_adapter.py` → OK（语法级；**Py2 实际运行仍未执行，UNVERIFIED**）。
  - `venv/bin/python3.10` 导入 `lite2_sim.onboard.runtime`、`host_ui.app.node`、`navigation_core.race_mission` → OK。
  - `Config.load('host_ui/config.json')`：`motion_source=custom`、`teb_motion` 生效、`max_forward=3.0`（现场值保留）。
  - `roslaunch --dump-params` 解析出 `allow_unknown=false`、`odom_topic=/odom`、`include_costmap_obstacles=true`、`static_layer.map_topic=/projected_map`、`track_unknown_space=true`。
  - 重启 `airace-web-console.service`：新 PID 1427、uvicorn 启动完成、8720 监听、`/api/status` 带 token 返回 200 语义（无 token 403）、journal 无 traceback。最终版 runtime（含探索目标补发）再次上传并重启（PID 6914），journal 无异常。
- TEB 空转冒烟（**未发目标、无运动**）：`move_base` + `teb_cmd_vel_adapter` 均上线；TEB 插件加载**零 Param Warning**；`rostopic info /cmd_vel` 显示**唯一发布者 `/move_base`、唯一订阅者 `/teb_cmd_vel_adapter`**（无隐藏消费者）；socket 文件 0600。冒烟后已停止两进程。
- 适配器 socket 覆盖实测：`python2 teb_cmd_vel_adapter.py _socket_path:=/dev/shm/teb-override-test.sock` 只创建该路径、默认路径未创建，随后清理；确认 `AIRACE_TEB_EXPORT_SOCK` 与脚本重映射一致，不存在静默不一致。
- 第二批（2026-11-25 晚）：runtime.py / transport.py / host_ui/app/config.py / host_ui/app（含结构解耦 Step 7b-2 的 node.py + exploration_control.py）再次上传，73 文件哈希 0 偏差。链路恢复后完成：`venv/bin/python3.10` 导入 runtime **OK**；重启 `airace-web-console.service`（新 PID 16305，无 traceback）；`/api/status` 已出现 `planner_feedback`（全字段）与 `motion_source=custom`，`nav.teb_requires_known_free=true` 回读一致。当前 `planner_feedback.state=DEGRADED / fault=operator_link_timeout` 属"无人持有操控权"的预期态，不是故障回归。
- 关键文件 sha256（本地=远端，部署脚本逐项校验）：
  - `lite2_sim/onboard/runtime.py` `263b4a128f1e5a8c…`
  - `host_ui/app/node.py` `737b880d545b12a8…`
  - `host_ui/app/config.py` `ec258ea42489c76a…`
  - `lite2_sim/hardware/teb_cmd_vel_adapter.py` `92f7514594267dd6…`
  - `lite2_sim/hardware/teb/teb_local_planner_params.yaml` `9ca36aac46b45a01…`
  - `lite2_sim/hardware/teb/move_base_teb.launch` `0d86def529455522…`
  - 部署用 config（现场值 + `teb_motion` 插入）`e4c8ac2d527fd179…`，仅存在于远端与 `tmp/xavier_pull_scripts/config_teb.json`，**不回写本地仓库**。

### 4.1 第三批部署清单（本地已实现/已验证，**尚未上 Xavier**）

本批只改运行时可观测与执行口径，不改 TEB 栈参数、不改桥、不改 ROS 话题。

前置：机器人解除使能、任务空闲、物理急停在手；先备份 `source/`、`host_ui/config.json`、`onboard_data/tasks.json`。

上传清单（逐文件 sha256 校验）：
- `host_ui/app/config.py`、`host_ui/app/node.py`
- `lite2_sim/onboard/runtime.py`、`lite2_sim/onboard/planner_suggestion.py`
- `lite2_sim/hardware/teb_cmd_vel_adapter.py`
- 现场 `host_ui/config.json`：就地补 `teb_motion.stagnation_s=5.0`、`stagnation_disp_m=0.05`、`stagnation_stop_s=15.0`；`goal_grace_s` 改为 `0.0`；**不要整文件覆盖现场值**。

重启顺序：
1. 重启 `airace-web-console.service`（runtime 加载新代码；`/api/status` 出现 `navigation` 块）。
2. 重启 `airace-nav-stack.service`（会重启 move_base/TEB 适配器；bridge 不动）。若现场不允许重启全栈，至少重启 `run_teb_navigation.sh` 起的适配器进程。

部署后只读核验（不发目标）：
- `python2 -m py_compile lite2_sim/hardware/teb_cmd_vel_adapter.py`；`venv/bin/python3.10` 导入 `lite2_sim.onboard.runtime`。
- `/api/status`：`navigation.backend=teb`、`motion_source=teb`、`planner_feedback.teb.adapter.state` 可见；未发目标时应为 `null` 或旧状态已清空。
- `rostopic info /airace/teb/cmd_vel`：发布者仅 `/move_base`，订阅者仅 `/teb_cmd_vel_adapter`。
- 日志中不再出现 `nav.motion_source` 静默生效；若现场 config 仍带该键，stderr 应出现"已废弃并被忽略"。

现场动作仍由用户本人按第 7 节执行；本清单不构成运动授权。

## 5. 证据分级

| 结论 | 等级 |
| --- | --- |
| TEB 0.8.4 可在本机加载、参数无告警；`/cmd_vel` 单一发布/订阅 | VERIFIED（机器人实机日志，2026-11-25，空转） |
| 运行时 `motion_source=teb` 分支、故障码、配置归一化 | OFFLINE-ONLY（`lite2_sim` 全量 + TEB 定向测试） |
| 全量离线回归 | **VERIFIED（OFFLINE-ONLY 环境）**：`python scripts/test_offline.py` 退出 0；host_ui 842 passed / 1 skipped、lite2_sim 446 passed / 9 skipped、performance 1 passed、前端 .cjs 五项全过、ruff 全绿；覆盖率 76%（16614 语句/3995 未覆盖，阈值 60）；定向：nav2 建议 34、TEB 来源 7、适配器 14/1 skipped、打包 13、第二批目标准入/反馈/栈配置 16 |
| TEB 已知自由口径、planner_feedback、栈配置不变量 | OFFLINE-ONLY（第二批测试）；部署与重启已 VERIFIED（`/api/status` 回读） |
| 适配器协议/限幅/重连/结果映射 | OFFLINE-ONLY（14 passed / 1 skipped，AF_UNIX 回环在 Windows 跳过） |
| 适配器在 Python2.7 下实际运行 | **启动与 socket 绑定 VERIFIED**（机器人上 `python2` 启动、`_socket_path:=/dev/shm/teb-override-test.sock` 只创建该路径、默认路径未创建）；goal/cmd_vel 回环仍 UNVERIFIED（未发目标） |
| 第三批：execute 跳过本地跟踪、探针/起点脱离不再二次限幅、旧目标迟到结果隔离、停滞事件与停车 | OFFLINE-ONLY（lite2_sim 454 passed / 9 skipped，定向 TEB/运行时测试；未上机） |
| 第三批：适配器 `status` 帧与 `PlannerSuggestion.last_status` | OFFLINE-ONLY（协议/服务端单测；未在 Python2.7 + ROS 定时器下运行） |
| 现场"基本原地不动"与两个约 8 秒周期的首个异常环节 | NEEDS-HW（需按第 7 节用 `teb_goal_waiting`/`teb_stagnation` 的 `chain` 取证） |
| 部署文件一致性与服务重启 | VERIFIED（sha256 0 偏差、进程/端口/日志） |
| StaticLayer 实际吃进 `/projected_map`、代价地图内容正确 | NEEDS-HW（空转时间短，未检查代价地图栅格） |
| TEB 实际避障、到点、frontier 探索、未知区口径 | NEEDS-HW（未发任何目标） |
| `min_obstacle_dist`/inflation/footprint 0.6×0.4 安全余量 | NEEDS-HW（机身包络 S0 第④项未标定） |

## 6. 已知风险与口径变化

1. **未知区语义变更为显式决定**：旧自研导航"未知可通行"，TEB 轨道改为 `track_unknown_space=true` + `allow_unknown=false`（未知视为不可通行），frontier 目标必须选在已知自由侧。这是用户 2026-11-25 计划的第 3 条约束，已写入配置注释；若现场出现"地图更新滞后导致路径全 blocked"，回退方式是临时把 `global_planner_params.yaml` 的 `allow_unknown` 改为 `true`，但必须记录为口径变更。
2. **恢复行为关闭**：move_base 不再旋转/清代价地图恢复；失败即 abort → 运行时暂停。后续若要恢复，需逐项验收。
3. **TEB 崩溃/停发速度**：运行时会因建议过期停车并暂停任务（`teb_suggestion_stale`），不会保留最后速度；该暂停属可恢复故障，建议恢复后自动续跑同一任务（2026-11-28 起，见 `NETWORK_DISCONNECT_TEST.md`）。
4. **TF 时效现场调参项**：TEB `transform_tolerance: 0.5`，而 11-23 受压期实测 TF 平均 0.208 s、max 0.662 s；若现场出现 extrapolation 告警，可把该值提到 0.7（costmap 侧已是 1.0），属现场调参，记 NEEDS-HW。
4. **部署同时带上了 11-24 未上线改动**：本地 runtime/node 树包含 RACE 赛道状态机、终点标志 H 识别与桥 `keepalive_frame` 加速度修复。这些代码此前只有离线证据（本次全量回归），本次随第一批一起部署到机载运行时；桥进程（`/home/ysc/airace_deployment_20261114/hardware/`）**未重启**，因此 keepalive 加速度修复要等桥重启后才真正生效（重启桥会触发 basic=8/9 固件保护，需按既有流程 `estop_reset(recover_protection)`，本批未做）。
6. **现场配置保护**：`host_ui/config.json` 保留现场值（如 `nav_operator_timeout_s=3.0`、`limits`、`goal_snap_radius_m=0.8`），只新增 `teb_motion`。本地仓库的 `config.json` 与现场值不同，后续不要再整文件覆盖现场。

## 7. 现场验收清单（由用户执行，助手不启动运动）

前置（全部满足才允许翻转）：

1. **`rostopic info /airace/teb/cmd_vel`**：发布者只有 `/move_base`，订阅者只有 `/teb_cmd_vel_adapter`（若出现其他订阅者，立即停手）；同时确认厂商 `/cmd_vel` 上**没有**发布者。
2. `roslaunch --dump-params` 与本报告一致；`teb_local_planner` 无 Param Warning。
3. 机器人姿态 `basic=6`、`armed` 可确认；物理急停在手；监护人到位。
4. 启动 `bash lite2_sim/hardware/run_teb_navigation.sh`（或在 TEB 栈常驻后再启动）。

翻转（低速首测）：

5. 编辑 `/home/ysc/airace_p6_onboard/source/host_ui/config.json`：确认 `teb_motion.goal_grace_s=0.0`（自动 6 s；现场若仍为 3.0 先改并记录）、`stagnation_stop_s=15.0`；重启 `airace-web-console.service`。确认 `/api/status` 的 `navigation.backend=teb`，`START` 时 `goal_selector=unified_frontier_v1`。
6. 首次只发 **≤1 m** GOTO，速度按 TEB 参数档（0.35 m/s 上限）；观察 `teb_control_source` 事件、`/airace/teb/cmd_vel` 频率、实际位移与停车。
7. **两个约 8 秒周期的定位**：先看 `planner_feedback.teb` 与 `planner_feedback.teb.adapter`：
   - `waiting=true`、`last_goal_age_s` 增长、适配器 `state=PENDING/ACTIVE` 且 `cmd_frames=0` → 首个异常在 move_base 规划/TEB 初始化，不在运行时门禁；保留 `teb_goal_waiting` 事件与 `goal_grace_remaining_s`。
   - `cmd_frames>0` 但 `teb_stagnation`/`teb_no_motion_stop` → 首个异常在建议→安全裁决→桥下发→底盘执行链，直接取事件里的 `chain`（含 `last_sent`、`last_stop`、实测位姿）。
   - `age_s>fresh_s` 且无新帧 → 适配器/TEB 出口停发，按 `teb_suggestion_stale` 处理。
8. 中止判据沿用现场口径：实测 >1.5× 档位、方向异常、位姿单拍 >0.3 m/15°、取消/急停后输出非零、通信断、监护人喊停。
9. 同一原因连续两次失败即停手回滚：远端解包 `backup_pre_teb_20261125.tar.gz`；不要仅把 `motion_source` 改回 `custom`（第三批后该键已被忽略）。

## 8. 回退

- 运行时不启动 TEB：第三批后不再有 `motion_source=custom` 回退；TEB 未起时任务会因 `teb_suggestion_stale` 停车并暂停（fail-closed），不会自动切回自研跟踪。该暂停属可恢复故障：建议恢复后自动续跑同一任务，TEB 适配器始终不可连时重试 10 次后记 `task_auto_resume_failed` 并要求人工继续。回退只能用下面的部署快照。
- 代码回退：远端解包 `/home/ysc/airace_p6_onboard/backup_pre_teb_20261125.tar.gz`；本地用 `F:\airace_archive\20261125_pre_teb\working_tree_tracked.patch` 与 `deployed_20261125/` 对照。

## 9. 本批边界（未做/后续）

- **`PointNavigator.update` 未物理删除**：机载 execute 模式已通过 `_uses_external_navigation()` 跳过逐拍调用（测试守护），但该类仍作为 `shadow_eval`、主机 mock、回放/工具与基准的离线夹具存在。彻底删除需要同步改写这些入口并失去部分离线跟踪回归，留待现场验收窗口关闭后单独立项。
- **`host_ui --link ssh_ros` 直连运动是遗留入口**：本批未删除；它仍可经 SSH 向 `/airace/cmd_vel` 发速度，**不得与机载 TEB 执行同时使用**。是否下线该入口需操作员决定，替代路径是机载 8720 控制台。
- **Web 前端未新增 `planner_feedback` 面板**：状态已进入 `/api/status` 与 `motion_state` 事件日志；前端展示（RUNNING/TEB_BLOCKED 等徽标）属后续 UI 批次，不改现有 `app.js` 结构。
- **结构解耦 Phase 1 已完成**（Step 7b-2，2026-11-25）；Phase 2（`navigation_core` 分组、`hardware` 拆 `bridge/guards/nodes/diagnostics`）按路线图"不在实机验收窗口内做跨包搬迁"**暂缓**，待现场验收窗口关闭后另立任务。
- **现场项**：动态障碍在线重规划、move_base 失败→frontier 重试/黑名单、坡道/S 弯/死胡同、机身包络安全余量——全部 NEEDS-HW，由用户本人按第 7 节执行。
- **待办（用户 2026-11-25 拍板）**：终点 H 标志识别保持默认开启提交；`finish_marker` 的**门控**（`image_valid` 与定位有效性校验、负向测试）列为**现场验收前待办**，不得写成已完成。
