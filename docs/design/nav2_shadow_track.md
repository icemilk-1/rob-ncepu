# Nav2 影子轨道（实验，不接运动）

日期：2026-11-22
状态：**影子实验**。Nav2 不持有运动权威；在 Track 1（现有栈首次自主 GOTO，见 `docs/design/plans/` 与首动 profile）通过 S0 现场验收前，本轨道不得向底盘输出任何速度。

## 1. 定位与边界

- 目标：验证 ROS2 Humble Nav2（MPPI + costmap）在 Lite2 真实传感器数据下的规划/跟踪表现，为后续"Nav2 接管规划跟踪"决策积累证据。
- 边界：不升级机载 OS/ROS（Ubuntu 18.04 + Melodic 不变）；不替换 hdl_graph_slam；不改变现有执行权威链（`OnboardExecutionTransport` → Unix socket → 厂商桥）。容器网络隔离、只读挂载、无速度出口是本轨道的安全设计，不是待修缺陷。
- 代码位置：`lite2_sim/nav2/`（2026-11-22 创建）、`lite2_sim/tests/nav2_shadow_smoke.py`、`lite2_sim/tests/nav2_field_probe.py`。运行时依赖（Docker 镜像、MPPI 二进制、依赖前缀、回放数据）**只存在于 Xavier**，仓库不可复现（见 §5 取回清单）。

## 2. 架构

```
Xavier ROS1 (Melodic)                    Docker 容器 (Humble, --network none)
/ projected_map /odom /rslidar_points     live_inputs.py ros2 (40 Hz poll)
/tf /tf_static (AnyMsg 快照)   ──文件镜像──▶  airace_nav2 命名空间 ROS2 话题
  live_inputs.py ros1                         │
  .ros1 文件写入 /dev/shm 镜像目录             ▼
                                   Nav2 (shadow.launch.py + shadow_params.yaml)
                                   planner/controller(MPPI)/bt_navigator/costmap
                                   frontier_explorer.py（可选探索）
                                   输出：仅容器内话题/日志，无 cmd_vel 出口
```

- `live_inputs.py ros1`：Melodic Python 2 `rospy.AnyMsg` 逐条把原始消息写入 `/dev/shm/airace-nav2.XXXX/` 的 `.ros1` 文件（`/tf`、`/tf_static` 按 `callerid` 拆文件，避免多发布者互相覆盖）。
- `live_inputs.py ros2`：容器内 `rosbags.typesys.ROS1→CDR` 转换后以 `airace_nav2` 命名空间重发布；map 用 transient_local，点云用 sensor QoS。
- `shadow.launch.py`：以 stock `nav2_bringup/nav2_params.yaml` 为底，覆盖 `shadow_params.yaml`（controller_frequency 20 Hz、MPPI、costmap、velocity_smoother、bt_navigator）。
- `run_xavier_nav2_field.sh`：`--network none --cap-drop ALL --security-opt no-new-privileges --cpus 4 --memory 2500m`，除镜像目录外全部 `:ro` 挂载；`run_field_replay.sh` 在容器内启动桥接与 Nav2。
- 输入契约（`live_inputs.py TOPICS`）：`/projected_map`、`/odom`、`/rslidar_points_self_filtered`、`/tf`、`/tf_static`。**注意**：`/rslidar_points_self_filtered` 与主栈 `/rslidar_points` 不同话题，运行前确认发布者在位。

## 3. 运行方式（Xavier）

**运行时依赖不在 `source/` 树里**，在发布包中（2026-11-22 现场核实）：
`/home/ysc/airace_p6_onboard/releases/nav2-slam-field.yhNyjRBN/`（`mppi-release/`、`bringup/`、
`dependencies/extracted/`、`python-deps/`、`ros2_standing/`、`nav2/`、`tests/`、`nav2-arm64.tar`）。
必须**从包根**运行，从 `source/lite2_sim/nav2` 运行会因相对路径找不到依赖。镜像
`ghcr.io/ros-navigation/nav2_docker:humble-field-arm64`（ID 224372d372b5，811MB）已在本机；
`ysc` 不在 docker 组，docker 命令需要 sudo / 已配置的免密入口。

```bash
cd /home/ysc/airace_p6_onboard/releases/nav2-slam-field.yhNyjRBN
sudo bash run_xavier_nav2_field.sh live   # 实时镜像影子
sudo bash run_xavier_nav2_field.sh        # ros2_standing 回放
AIRACE_NAV2_EXPLORE_TEST=true sudo bash run_xavier_nav2_field.sh live
```

包内脚本比仓库副本多两个环境变量 `AIRACE_NAV2_REPLAY_RATE` / `AIRACE_NAV2_OBSERVE_S`；
日志在容器 `/tmp`（`--rm` 后丢失），证据须抓 launcher 的 stdout，成功行形如
`Default Nav2 tree to disconnected MPPI output: vx=… wz=…`。以包内脚本为准，仓库副本仅作参考。

前置：ROS master 在运行；`/projected_map`、`/odom`、`/rslidar_points_self_filtered`、TF 在线。

## 4. 证据状态

- **2026-11-22 影子回放 PASS（VERIFIED，影子、无运动）**：包内 `ros2_standing` 回放，
  `NavFn path: 32 poses` → `Default Nav2 tree to disconnected MPPI output: vx=0.009 m/s, wz=0.012 rad/s`，rc=0；
  全程 `--network none`、无 cmd_vel 出口。证据：`docs/acceptance/evidence/nav2_shadow_20261122/shadow_probe_replay.log`。
- **2026-11-22 实时影子 BLOCKED（依赖位姿门禁）**：三次实时运行输入/生命周期/代价地图在线，但 NavFn 对 6 个近场目标
  全部拒绝（status=6）；地图 667×436→765×436，机器人地图位姿 (8.679,1.166)→(13.656,1.256) 跳变 5 m 后，
  近场 ±1.5 m `occupied_or_inscribed=894`，起点被判在障碍内。与主栈标定时的 12 m 跳变同源（map→odom 被图修正重写后直接被采信）。
  证据：`docs/acceptance/evidence/nav2_shadow_20261122/RUN_STATUS.md`。
  解除条件：`pose_gate` 有界校正门禁接线并完成一轮 shadow 观测（见 `docs/design/self_point_filter_plan.md` 同目录计划与 peer 分析）。
- 实时点云时间戳被代价地图 TF 缓存丢弃（`Message Filter ... earlier than all the data in the transform cache`），
  主机源龄正常（cloud 0.038 s / tf 0.459 s）；待与位姿门禁/RTC 一并排查。
- **2026-11-22 位姿门禁接线并 shadow 上线**：三层 `pose_gate`（CorrectionGate/PoseStepGate/MapOdomConsistencyGate）
  已接入 ingress，默认 `AIRACE_POSE_GATE=shadow`（只在 `/api/status` 的 `localization.pose_gate` 里观测，
  不改 valid）；真机观测正常（步长统计在累积）。实时影子恢复需：①shadow 收集正常回环分布后 `arm`；②RTC/时钟排查。
- **2026-11-22 `graph_active` 解耦（C1，上机阻塞前置）**：现场静止 21 s 实测 read_until
  （frame_id=`/rslidar_points_self_filtered`）以 21.5–21.8 Hz 连续发布（最大间隔 0.143 s），
  **"静止即停发"不成立**。已核实两个事实：①ingress 白名单只认 `/rslidar_points`/`/filtered_points`，
  旧栈的 self_filtered 消息从不更新活动时间戳（部署后实测 `graph_activity_age_s` 0.005–0.12 s，
  `graph_active=true`）；②旧代码把 `graph_active` 串进 `localization.valid`，等于把定位/运动绑在
  一个未校准的诊断信号上。**"0.1–0.5 s 翻转"的成因尚未定论**：同批实测 `pose age_s` 0.16–0.42 s、
  `map_correction_age_s` 32–46 s（增长但 `map_correction_valid=true`），翻转也可能来自 TF/位姿年龄分支；
  需 d9 记录每次翻转时的 `localization.reason` 字符串再定稿，文档暂不写"根因已定位"。
  修复：①白名单加入 self_filtered；②`graph_active` 只做慢诊断（`graph_activity_max_age_s`
  默认 2.0 s、`graph_activity_warn_age_s` 默认 10 s，环境变量 `AIRACE_GRAPH_ACTIVITY_*` 与 ROS 私有参数
  双通道覆盖），`localization.valid` 只由 TF/定位年龄、校正样本接收时新鲜度、pose_gate 决定；
  ③新增 `graph_activity_stale`、`graph_activity_recovered` 事件（warn/info，只记录）。
  代价：过期但仍存在的障碍可能被规划穿越（操作员 2026-11-22 决定：动态过期格落 unknown、保留
  `allow_unknown: true`），补偿靠 C 方案 costmap（static `/projected_map` 只做结构 + local obstacle_layer
  新鲜点云）、低速档位与物理急停。
- **2026-11-22 costmap C 方案（C1）**：`shadow_params.yaml` 局部代价地图
  `footprint_clearing_enabled: true`、`obstacle/raytrace_min_range 0.42`（足迹角点半对角线 0.372 m、
  含 padding≈0.402 m）、`inflation_radius 0.42`/`cost_scaling_factor 4.0`（local 与 global 同值）；
  `track_unknown_space` **local/global 均 true**——过期格落 unknown（用户答复“2”），未知可通行由
  planner `allow_unknown: true` 控制，不能把 unknown 当 free；
  速度统一 0–3：`vx_max/wz_max 3.0`、`velocity_smoother` max `[3.0,0,3.0]`/min `[-3.0,0,-3.0]`、
  accel/decel `3.0`、`behavior_server.max_rotational_vel 3.0`；`execution_guard` `MAX_*`/`ONBOARD_MAX_*` 3.0；
  桥加速度默认 3.0。**`min_obstacle_height: -0.27` 仍待雷达安装高度实测确认（NEEDS-HW）**。
- **2026-11-22 实时容器时间域阻塞（未解除）**：live 容器 `nav2.log` 出现 26 条 `Message Filter dropping`
  与 365 条 `observation buffer not updated`（34–37 s 窗口）——代价地图障碍层没有更新，任何 costmap
  参数实验在时间戳/TF 修复前都不可归因。**这不改变 C1 参数的正确性，但上机 live 前必须先修时间域。**
- **relay 联调**：`cmd_vel_relay.py` 已修复 `address_family=AF_UNIX`、rclpy `_clients` 命名冲突；并完成并发/鉴权加固：
  每客户端独立发送线程 + 有界队列（NDJSON 不撕裂、不阻塞 executor）、goal 锁与新目标先取消旧句柄、
  `rclpy.init(args=sys.argv[1:])`、`SO_PEERCRED` 按 `AIRACE_NAV2_ALLOWED_UIDS`（默认 0,1000）拒绝非法客户端。
  默认订阅 **`cmd_vel`**（stock bringup 的 final mux；可用 `AIRACE_NAV2_CMD_VEL_TOPIC` 覆盖）。接入真实运动前
  必须完成 S0 前检查：①改订 **`cmd_vel_nav`**（pre-smoother 控制器输出）并用 `ros2 topic info -v` 证明发布者唯一
  （代价：失去 smoother 斜坡，仅剩 execution_guard 加速度限制）；②relay 生命周期项 P8/P9、P19（新目标前 cancel
  的完成顺序）关闭；③确认 `AIRACE_NAV2_ALLOWED_UIDS` 非空（空集合现在会拒绝启动）。
  已修：P14（result 独立控制窄道，不被 cmd_vel 挤掉）、P15（writer 队列满时关 socket 退出）、P20（result 读取异常回落）、
  **P7（goal 入口校验：x/y 缺失或非有限 → `goal_invalid` 且不发目标；yaw 可选但须有限）**、
  **P24（relay 单实例保护：启动前探测 socket，已可连接则拒绝启动，不删在听路径）**——P7/P24 待容器内验证；
  **排障指纹**：控制窄道满时 relay 主动断开，主机侧表现为 `nav2_transport_event`（relay_closed）+ `rejected` 计数 +1 +
  周期性重连与 seq 复位，属设计行为而非故障。
  **僵尸连接自愈**：relay 被 FORCE_START 接管后旧 AF_UNIX 连接仍挂在僵尸 inode 上；适配器在"连接存在但
  `max(10×stale_s, 5 s)` 无任何字节"时主动断开（记 `nav2_transport_event` 的 `silent_connection` warn），
  下次 `poll/send_goal` 走 `connect()` 重连并复位 seq。运维剧本因此不再需要重启机载 runtime：
  只重启 relay 后，机载侧应在 ~5 s 内自愈；端到端负例与 d9 的容器负例合并验证。
  **接线语义（S0 场景）**：HostNode.tick 每拍调用 `ensure_connected()`（1 s 节流）——看门狗断开后**不需要 goal/cancel**
  也会自行重连；但**被 stale 暂停的 GOTO 不会自动续跑**，需操作员重新下发。端到端用例：接管/重启 relay 后不发新目标，
  仅观察 `status()["connected"]` 在 ≤5 s 内回到 True；另一条：暂停中的任务保持 paused。
  **重复下发口径（S0 前）**：接管瞬间写进僵尸连接的 goal 帧可能已落入对端缓冲，重连后同目标可能被再发一次；
  不引入 goal_id 去重状态机，接受"可能重复下发同一目标，Nav2 以后到者为准"，S0 端到端断言为
  "**最终只有一个活动目标在跑**"而非"只发了一帧"。收到任何 result 帧后看门狗自动停表，下一次 `send_goal` 重新武装；
  重连宽限期内 `poll()` 返回 `waiting=True` 的零建议，机载侧不把它记为"Nav2 建议=0"、也不触发 stale。
  **结果可行动窗口**与瞬态故障抑制窗口（1.0 s）显式解耦：`nav2_motion.result_actionable_s`（0=自动
  `max(3×stale, 2.0)`）；其它故障存在期间到达的拒绝，超过该窗口后只记 `nav2_result_expired` warn、不暂停
  （拒绝被丢时机器人并不消费建议，不增加运动风险）。
  看门狗在收到结果帧后停表，`send_goal` 或收到新的 `cmd_vel` 帧时重新武装；**容器内 probe 直接下发
  Action（绕过机载 `send_goal`）的路径不被看门狗覆盖**——live 阶段不允许绕过机载下发目标。

取回清单（Windows → Xavier，`ysc@192.168.1.103`）：

```bash
docker images --digests | grep -i nav2_docker
ls -la /home/ysc/airace_p6_onboard/source/{mppi-release,bringup,dependencies/extracted,ros2_standing,python-deps}
ls -d /tmp/airace-nav2-field.* 2>/dev/null && cat /tmp/airace-nav2-field.*/nav2.log /tmp/airace-nav2-field.*/input.log
sha256sum /home/ysc/airace_p6_onboard/source/mppi-release/opt/ros/humble/lib/libmppi_*.so
journalctl -u airace-nav-stack --since "2026-11-22 00:00" | tail -400
```

产物归档到 `docs/acceptance/evidence/nav2_shadow_<date>/`（docker digest、nav2/input 日志、probe 输出、.so 校验和、journal 窗口），并在本文件 §4 更新等级。

## 5. 速度出口（已实现，默认关闭；影子联调后再开）

实现（2026-11-22，仓库侧）：

- 容器内中继 `lite2_sim/nav2/cmd_vel_relay.py`：订阅 `cmd_vel`、Unix 流套接字（默认 `/field/export/airaice-nav2.sock`，
  由 `AIRACE_NAV2_EXPORT_SOCK` 覆盖），转发 `navigate_to_pose` 目标/取消。
  **地图源 split-brain 硬约束**：`live_inputs.py` 固定把 map 映射到 `/projected_map`，而
  `navigation_mapping.launch` 在 `enable_dynamic_map_layer=true` 时会把 host map_topic 切到
  `/p5_dynamic_map`。操作员 2026-11-22 决定"动态层不作为运动地图源"——**动态层保持关闭**；若将来开启，
  必须同步参数化 live_inputs 的 map 源，否则 UI 与 Nav2 对同一环境认知分叉且不可见。
  中继每 5 s 输出 `cmd_vel stats: frames/nonzero/max_linear/max_abs_wz` 到容器日志，用于证明订阅时机
  与非零帧捕获（2026-11-22 现场请求，协议不变）。
  协议 v1 = **换行分隔 JSON**：relay→host `{"type":"cmd_vel","seq":N,"stamp":monotonic,"linear":vx,"angular":wz}`、
  `{"type":"result","status":...}`；host→relay `{"type":"goal","x","y","yaw"}`、`{"type":"cancel"}`。
- 机载适配器 `lite2_sim/onboard/nav2_suggestion.py`：seq 严格递增、有限值、限幅、时效（fresh 0.2 s / stale 0.3 s）校验；
  非法样本拒绝并计数。只产生"建议"，最终输出仍过 SafetyCore / 桥租约与 watchdog。
- 双闸配置：`nav.motion_source: custom|nav2`（默认 custom）+ `nav2_motion.enabled`（默认 false）、`socket_path`、
  `stale_s`。仅 execute 模式且存在 socket 路径时才创建适配器。
- runtime 接线：GOTO 准入后同一目标下发 Nav2；`HostNode.tick` 在 nav2 模式下用适配器建议替代纯追踪指令
  （状态机仍由 `PointNavigator` 驱动，到达/卡死判定不变）；建议过期 → `nav2_suggestion_stale` → 既有 `_halt` 暂停；
  `_halt` 同时 cancel Nav2 目标；`/api/status` 暴露 `nav2` 诊断。
- 联调接线：主机建 `/dev/shm/airace-nav2-export`（0777）→ 容器唯一可写挂载 `--volume /dev/shm/airace-nav2-export:/field/export`；
  relay 与 Nav2 同容器启动；socket 0666（容器 root/主机 ysc 跨用户）。
- 测试：`lite2_sim/tests/test_nav2_suggestion.py`、`test_nav2_integration.py`（10 项，含 stale 暂停与 custom 隔离）。

否决案不变：B) 独立持租约执行器——复制安全逻辑、破坏单权威；C) 容器开 UDP/TCP 出口——破坏影子隔离。

## 6. explore_lite 说明

`ros1_ws/src/vendor/m-explore`（explore_lite 2.1.4）是 ROS1/`move_base` 系，与主栈（共享 frontier core）和本 Nav2 轨道都不匹配；机上是否编译未核实。保持 vendored、不接线、不纳入验收。Track 2 探索用 `lite2_sim/nav2/frontier_explorer.py`；主栈探索用 `navigation_core`。

## 6. 实机 runbook（2026-11-22，供现场取证使用）

### 6.1 资产清单

| 资产 | 位置 | 归属/复制方式 |
| --- | --- | --- |
| Nav2 运行包（镜像/MPPI/bringup/deps/回放数据） | Xavier `/home/ysc/airace_p6_onboard/releases/nav2-slam-field.yhNyjRBN/` | 仅机器上有；由影子会话维护，不进仓库 |
| 容器内 relay | 包内 `nav2/cmd_vel_relay.py`（源自仓库 `lite2_sim/nav2/cmd_vel_relay.py`） | d9 手动复制+记录 sha256 |
| 机载适配器 | `lite2_sim/onboard/nav2_suggestion.py` | 随源码树部署（本会话） |
| socket | 主机 `/dev/shm/airace-nav2-export/airace-nav2.sock`（0777 目录/0666 socket） | launcher 建目录；relay 建 socket |

**部署一致性检查（切换 `motion_source=nav2` 前必做）**：

```bash
cd <deploy_root>
systemctl show airace-web-console -p ExecStart -p WorkingDirectory   # 必须指向 source/
sha256sum lite2_sim/onboard/nav2_suggestion.py lite2_sim/onboard/runtime.py host_ui/app/node.py
```

与本地源逐一比对（2026-11-22 部署基线：`nav2_suggestion.py c4e761837ab45c8e…`、
`runtime.py 4e183254f6763c76…`、`node.py f97330e3e3c73c32…`；早前的 `bfcc3d4b…/70618a5d…/
88b84723…` 已过期）。不一致时保持 `motion_source=custom`、`nav2_motion.enabled=false`，先同步并
重启 web-console，再复核——**不得在版本不一致时动运动闸**。

### 6.2 开关矩阵与回滚

| 配置 | 默认 | 作用 | 回滚 |
| --- | --- | --- | --- |
| `nav.motion_source` | `custom` | `nav2` 时 tick 用适配器建议替代纯追踪 | 改回 `custom` + 重启 web-console |
| `nav2_motion.enabled` | `false` | 创建适配器（仅 execute 且路径存在） | 置 false |
| `nav2_motion.socket_path` | `""` | relay socket 路径（可被 `AIRACE_NAV2_EXPORT_SOCK` 覆盖） | — |
| `nav2_motion.stale_s` / `fresh_s` | 0.3 / 0.2 | 建议可用窗口 | — |
| `nav2_motion.silence_reconnect_s` | 0=自动(≥5 s) | 僵尸连接看门狗 | — |
| `nav2_motion.result_actionable_s` | 0=自动(≥2 s) | 动作结果可行动窗口 | — |

完整回滚：`motion_source=custom` → 停 relay/容器 → `POST /api/stop` → 确认 `/api/status` `safety.output` 为零 → 重启 web-console。

### 6.3 观测面（事件/字段）

- `nav2_suggestion_stale`（任务暂停，`last_stop.acknowledgement_scope` 记录零点确认范围）；
- `nav2_goal_rejected`（result 门禁：`goal_rejected`/`action_server_unavailable`）；
- `nav2_result_status`（info，非门禁终态：cancel_requested/STATUS_*）；`nav2_result_expired`（warn，超可行动窗口）；
- `nav2_transport_event`（warn，relay_closed/bad_json/silent_connection/silent_at_send，带 age/threshold）；
- `/api/status`：`nav2.connected/messages/rejected/last_seq/age_s/result/result_pending`、`localization.pose_gate`、
  `first_motion`；`nav2.age_s`/`stamp_monotonic` 与注入时钟同域，不可与 ROS/host 墙钟直接相减。

### 6.4 验收记录 schema（单位/时钟域）

每次运行记录：`started_at`（host wall）、`task_id`、`nav2.connected_before/after`、`cmd_vel` 的 `seq/age_s`
（适配器单调时钟）、`events[]`（code/level/detail 与 `age_s/threshold_s`）、`last_stop{reason, sdk_stop_confirmed,
acknowledgement_scope}`、`localization.valid/pose_gate`、`result` 快照。失败判据：出现任何 `nav2_*` 事件时机器
必须处于零速/暂停；`motion_source=nav2` 下不允许出现无事件的速度来源切换；`pose_gate` arm 模式越界必须 valid=False。

### 6.5 首次实机顺序（仅 GOTO，不启探索）

1. 只读体检（link/depth/battery/estop/localization/pose_gate shadow）；
2. 影子观测：容器 live + relay，`motion_source=custom`，确认 `nav2.connected=true`、`cmd_vel` 到达但不驱动；
3. 切 `motion_source=nav2` + `nav2_motion.enabled=true`（web-console 重启），站起/使能；
4. 1 m / 0.3 m/s GOTO：先 shadow 观测 seq/年龄与 `nav2_control_source` 事件，再一次真走；监护人+物理急停在位；
5. 任何定位跳变、门禁拒绝或事件异常 → 立即按 6.2 回滚；
6. 取证：`nav2_suggestion_stale`、`nav2_goal_rejected`、故障窗口内 `nav2_result_expired` 各一次（可先用本机
   fake relay 确定性触发门禁，再与真实容器结果对照）；证据按五档入 `docs/acceptance/evidence/nav2_shadow_20261122/`。

## 7. 风险

- **`map_correction_valid` 是"接收时新鲜"不是"现在新鲜"（2026-11-22，用户选 A）**：
  ingress 的 `accepted_at_receipt` 只在 `odom2pub` 到达那一刻判定；现场只读采样 `map_correction_age_s`
  319→329 s（`source_stamp_s` 12 s 内完全不变）而 `valid=true`、`exact_tf=true`。用户决定：
  **当前年龄只做诊断**——`correction_health` 新增 `map_correction_currently_fresh`（当前年龄 ≤
  `map_correction_max_age_s`，8 s 仅为占位）、runtime 新增 `map_correction_stale`（warn）/
  `map_correction_fresh`（info）慢告警；**不参与 valid、不锁死静止**。N 待 d9 实测"运动时 odom2pub
  间隔"再定；`pose_gate` 的 MapOdom 一致性 arm 后作为兜底。**准入侧备选（未实施，用户选项 B/C）**：
长时静止后的第一个 GOTO 前做一次"要么收到新校正、要么 MapOdom 一致性在 N 秒内通过"的准入检查，
避免前 1–2 秒拿陈旧外推起步；它属于 `set_goal`/`_start_task` 准入而非 tick 门禁，需操作员决定。
**残余洞（待决策）**：桥侧加速度取自 ROS 参数 `~obstacle_calibration`，缺省值已用 3.0 常量，
但现场标定 JSON 若写 4.0/5.0 不会被钳制——是否在加载时按常量钳制需操作员拍板。
- **跨层加速度与反向上限（2026-11-22 已收口）**：`execution_guard` 新增 `MAX_FORWARD_ACCEL_M_S2`/
  `MAX_YAW_ACCEL_RAD_S2`/`ONBOARD_MAX_REVERSE_M_S=3.0`，`lite2_live` 的 `limit_acceleration` 与 execute
  模式 `velocity_limits` 改引用常量（原先 reverse 硬编码 0.5）；host `config.py` 的 accel 钳制改为 0–3；
  `test_limit_unity` 增加桥侧 accel 与 reverse 常量对 config 的相等断言。
- 文件镜像链路未验证实时性：40 Hz 轮询、动态 TF 多发布者拆分、map/点云源时间与容器时钟对齐；先用 `nav2_field_probe.py` 记录端到端年龄再谈接管。
- 镜像/MPPI/依赖只存在于机器上，仓库不可复现——换机或重装即丢失，归档任务见 §4。
- Xavier 上同时运行 SLAM + 桥 + Nav2 容器的 CPU/内存余量（容器限 4 CPU/2.5 GB）；不与真机运动场景叠加测试。
- 2018 RTC 时钟导致 TF/时效判读复杂化，与主栈同一风险。