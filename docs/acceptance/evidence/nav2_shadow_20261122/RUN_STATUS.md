# Nav2 影子运行记录（2026-11-22）

- 目标机：Lite2 / Xavier NX `192.168.1.103`（Ubuntu 18.04 + ROS Melodic，RTC 停在 2018）
- 运行包：`/home/ysc/airace_p6_onboard/releases/nav2-slam-field.yhNyjRBN`
- 镜像：`ghcr.io/ros-navigation/nav2_docker:humble-field-arm64`，ID `sha256:224372d372b5...`
- 入口：包根 `sudo bash run_xavier_nav2_field.sh live`（实时）或 `... run_xavier_nav2_field.sh`（回放）；`ysc` 不在 docker 组，必须 sudo
- 安全边界：容器 `--network none`、无 `cmd_vel` 出口、无运动指令；未连接 8720 WS、未 claim/arm、未重启桥/nav-stack/8720
- 等级：**VERIFIED（影子，回放，仅规划/跟踪，无运动）**；实时影子 **BLOCKED（定位/建图跳变）**。任何情况下不等于运动验收。

## 1. 结果

### 1.1 回放影子：PASS

```
Field inputs map=207x211 odom=odom->base_link cloud=27497 points in rslidar; local=120x120 global=207x211
Robot in map (-0.456, -0.195) grid row=189 col=120
Near-field costmap cells: traversable=167, occupied_or_inscribed=1090, unknown=143
NavFn path: 32 poses
Default Nav2 tree to disconnected MPPI output: vx=0.009 m/s, wz=0.012 rad/s
```

- 日志：`shadow_probe_replay.log`
- 判定依据：`lite2_sim/tests/nav2_field_probe.py`（`0 ≤ vx ≤ 0.301`、`|wz| ≤ 0.651`、路径点数 > 1）
- 结论：Humble Nav2（NavFn + MPPI + BT + velocity_smoother）在记录包上可规划、可输出容器内非零速度；**该速度从未离开容器**。

### 1.2 实时影子：BLOCKED（定位/建图跳变，非 Nav2 参数）

三次实时运行均到达“输入/生命周期/代价地图在线”，但 NavFn 拒绝所有近场目标：

```
GridBased: failed to create plan with tolerance 0.10.
Planning algorithm failed to generate a valid path to (14.48, 1.73)
[compute_path_to_pose] [ActionServer] Aborting handle.   # status=6
```

同一次运行的关键证据：

- 地图尺寸从 `667x436` 变为 `765x436`；
- 机器人地图位姿从 `(8.679, 1.166)` 跳到 `(13.656, 1.256)`（现场会话独立观测到 1.0 m/s 段一次约 12 m / 5 s 的位姿跳变；odom 当时约 0.36 m/s）；
- 跳跃后近场 ±30 格统计：`traversable=534, occupied_or_inscribed=894, unknown=0`，起点被判在占据/内切区；
- 全局代价地图启动阶段还有一次 TF 历史不足（`Lookup would require extrapolation into the past`），在激活完成后消失。

结论：实时影子失败的直接原因是**定位/建图层跳变把地图位姿放进障碍区**，不是 NavFn/MPPI 参数；在定位与地图一致性恢复前，实时 A/B 不可判。

### 1.3 输入桥遗留问题（未挡回放，影响实时障碍层）

代价地图持续丢弃点云：

```
Message Filter dropping message: frame 'rslidar' at time ... reason 'the timestamp on the message is earlier than all the data in the transform cache'
```

主机端抽样 `/rslidar_points_self_filtered` 龄 0.038 s、`/odom` 0.472 s、`/tf` 0.459 s、`/projected_map` 2.599 s，说明源时间本身新鲜；问题在镜像/容器侧的时间窗或 TF 缓存。回放不含此问题。实时接管 A/B 前需补端到端年龄日志并修正。

### 1.4 relay 端到端联调（回放）：BLOCKED（relay 两处代码 bug，均已报告）

按现场会话 v1 接线完成包内改造后，回放影子仍 PASS（NavFn 32–33 poses，MPPI `vx=0.016–0.017 m/s`）。主机适配器联调经历两次 relay 侧失败：

1. **AF_INET bug（已修）**：`RelayServer(socketserver.ThreadingTCPServer)` 缺少 `address_family = socket.AF_UNIX`，socket 未创建，适配器 `connect: [Errno 2]`。现场会话修复后，socket 正常建立，适配器 **CONNECTED t=5.4**，证明可写挂载、0777 目录、0666 socket 与主机适配器全部打通。日志：`relay_integration_af_inet_bug.log`。
2. **rclpy `_clients` 冲突（待修）**：`CmdVelRelay.__init__` 的 `self._clients = []` 覆盖了 rclpy `Node._clients`；`attach()` 放入客户端 socket 后，executor 遍历 `node.clients` 把 socket 当 ROS service client：

```
AttributeError: 'socket' object has no attribute '_executor_event'
AttributeError: 'socket' object has no attribute 'destroy'   # destroy_node()
```

修复：把 relay 自己的客户端列表改名为 `_relay_clients`（同步 `attach/detach/broadcast`），避开 rclpy 内部属性名。日志：`relay_integration_rclpy_clients_bug.log`。

修好同步到包后重跑本联调；live 仍受 pose_gate 分布与 RTC 排查约束。

### 1.5 联调中断（机器人离线，2026-11-22）

- 第二处 relay 修复（`_relay_clients`）同步进包后开始回放联调；命令刚启动 replay（打印 `Replay logs: …`）即 SSH 断开（10054）。
- 随后两台 PC 均只剩 USB 共享网段 `192.168.231.x`，`192.168.1.103` ping 100% 丢包，扫描不到任何 `YSC-JYML-*` 热点；TCP 22/8720 的“成功”为代理 TUN 假阳性。
- 现场会话确认机器人离线（大概率断电或电池耗尽），正在重新上电。
- **该次中断不作为 relay 代码问题的证据**；恢复后先做四项只读检查（`docker ps -a`、`/dev/shm/airace-nav2-export/`、`/tmp/airace_relay_probe.log`、残留进程），再重跑联调。

### 1.6 relay 独立只读审查（airace-clean-e0）

范围：`lite2_sim/nav2/cmd_vel_relay.py` 全文 153 行，未起容器（静态判定，OFFLINE-ONLY）。

高优先级：

- **P1 `--ros-args` 被丢弃（静态确认）**：`main()` 为裸 `rclpy.init()`，未传 `sys.argv`；Node 也未传 `namespace=`。命令行 `-r __ns:=/airace_nav2` 不生效，命名空间只能靠 `ROS_NAMESPACE` 兜底；需容器内以 `ros2 node info` / `ros2 topic info -v` 定档。建议 `rclpy.init(args=sys.argv[1:])`。
- **P2 NDJSON 帧可撕裂**：`broadcast` 只锁客户端列表，未锁“序列化+sendall”；`_on_cmd_vel`（executor 线程）与 goal/cancel handler 线程可并发写同一 socket。
- **P3 阻塞发送拖垮 spin**：`sendall` 在 executor 线程对阻塞 socket 发送，读端停摆会挂住 spin，连带 Nav2 回调。
- **P4 目标句柄覆盖/取消丢失**：新 goal 不取消旧句柄；`_goal_handle` 跨线程无锁；取消可能广播成功但实际未发生。
- **P5 重启后 seq 归零**：relay 每次容器重启 `_seq` 从 0 开始，主机 `_last_seq` 跨连接保留 → 永久 `sequence_not_increasing`/stale；需 `boot_id`/session 或连接时复位。

中优先级：P6 客户端无上限；**P7 goal 数值校验（已修；静态 + 回放容器负例通过）**：`handle_goal` 先做 x/y 必填 + 三者有限性校验，缺字段或 NaN/inf → `broadcast_control({"type":"result","status":"goal_invalid"})` 且不发目标，后续只用校验后的值；P8 关停不关客户端、不撤 socket 文件；P9 无 SIGTERM 处理。

安全/权限：

- **P10**：订阅的是 Nav2 末端 `cmd_vel` mux，任何能写该话题的发布者都能经此出口驱动底盘；接运动前需改为控制器输出或带 `source`/`goal_id` 校验。
- **P11**：socket 0666 允许任意本机 uid 注入 goal；建议 `SO_PEERCRED` 校验对端 uid。
- **P12**：协议注释的 `stamp` 是容器内 monotonic，主机不可比；需写明语义或删除。

结论：**relay 尚不具备运动出口资格**；影子联调前先修 P1/P2/P3/P4/P5。该审查不改变“回放影子 PASS / 实时 BLOCKED”的既有结论。

### 1.7 relay 修复复核（静态，机器人离线未部署）

现场会话已修 P1/P2/P3/P5/P11，复核确认：

- P1：`rclpy.init(args=sys.argv[1:])`，`--ros-args` 生效；
- P2/P3：每客户端 `ClientWriter`（有界队列 + 独立发送线程），广播不再直接 `sendall`；
- P5：主机 `connect()` 复位 `_last_seq`；
- P11：`SO_PEERCRED` + `AIRACE_NAV2_ALLOWED_UIDS`（默认 `0,1000`）。

仍有问题：

- ~~**P4 残余**~~（已修，静态）：`_goal_result` 现在绑定句柄身份，只有 `self._goal_handle is goal_handle` 才清空；`handle_cancel` 无活动目标回播 `no_active_goal`。
- ~~**P13**~~（已修，静态）：`DEFAULT_TOPIC` 改回 `cmd_vel`，与 stock bringup 的 smoother 输出 remap 一致；包内脚本保留 `AIRACE_NAV2_CMD_VEL_TOPIC=cmd_vel` 作为显式声明。**接运动前**按 P10 改订 `cmd_vel_nav`，前提是 `ros2 topic info -v` 确认发布者唯一。
- P8/P9（关停不关客户端/无 SIGTERM）未修，接运动前必须补；不影响影子联调（容器退出即断）。

证据等级：静态 OFFLINE-ONLY；P13 需容器内 `ros2 topic info -v` 最终定档；P4 取消语义需主机侧联调验证。

### 1.8 relay delta 复审（airace-clean-e0，静态）

- **P1/P2/P3/P4/P5/P11 六项全部闭合**（静态判定），无阻塞联调的问题。
- P8/P9（关停路径）对容器退出场景无害：`docker stop` 后内核关 fd，主机侧 `recv` 得到 EOF；socket 残留文件由下次启动 unlink 处理。
- 新增建议（不阻塞本轮回放联调）：
  - **P15**：`ClientWriter.close()` 在队列满时 `put_nowait(None)` 被吞，writer 线程不退出；建议 Event 停止位或 `put(None, timeout)` 失败后直接关 socket。
  - **P23**：`AIRACE_NAV2_ALLOWED_UIDS` 为空/全非法时得到空集合，所有客户端被拒且只表现为 EOF；建议空集合视为配置错误、拒绝启动。
  - **P14**：`result` 帧与 cmd_vel 共用 drop-oldest 队列，`goal_rejected`/`cancel_requested` 可能被静默丢弃；建议 result 走独立窄道。
  - **P19/P20**：新 goal 前取消旧 goal 不等 future；`_goal_result` 的 `future.result().status` 无异常保护。
- P10 的正确落点是 `cmd_vel_nav`（pre-smoother），代价是失去 velocity_smoother 斜坡，只剩机侧 `execution_guard` 加速度限制；上真机前需单独确认，且先以 `ros2 topic info -v` 证明发布者唯一。
- P13：代码注释仍写“订阅控制器自身输出”，与 `DEFAULT_TOPIC=cmd_vel`（smoother 后最终话题）矛盾，需改注释以免误读。

### 1.9 relay 收尾修复（静态，机器人离线未部署）

现场会话已按复审收尾，静态复核：

- **P15 已修**：`ClientWriter` 增加 `stop_event`；`close()` 队列满时直接关 socket 打断 `sendall`，线程必退。
- **P23 已修**：`ALLOWED_UIDS` 解析为空 → 启动 `RuntimeError`，不会出现“全部拒绝但主机只看到 EOF”。
- **P14 已修**：`result`/`cancel` 走 `broadcast_control` 独立窄道；`action_server_unavailable`、`goal_rejected`、`goal_response_error`、`no_active_goal`、`cancel_requested`、`result_error` 全部使用该通道（grep 已核对）。
- **P20 已修**：`_goal_response`/`_goal_result` 的 future 读取带异常回落。
- **P19/P10/P8/P9** 已写入 `docs/design/nav2_shadow_track.md` 的 S0 前检查（P10 落点 `cmd_vel_nav`、发布者唯一验证、失去 smoother 斜坡的代价；P19 cancel 顺序；P8/P9 关停路径）。
- 文档注释已对齐：`cmd_vel_relay.py` 现明确写“默认订阅 final mux `cmd_vel`（stock bringup 中 smoother 之后）保回放功能；S0 接运动前改订 pre-smoother 的 `cmd_vel_nav`，并用 `ros2 topic info -v` 证明发布者唯一（代价：失去 smoother 斜坡）”。

至此 relay 静态无阻塞联调项；机器人恢复后上传新版 relay + `AIRACE_NAV2_CMD_VEL_TOPIC=cmd_vel` 重跑回放联调。所有修复仍需容器内验证，等级 OFFLINE-ONLY（静态），不得写成运动验收。

待上传的本地包副本 relay：sha256 `9b5124d89a74ba5de486430e236cdeb695278677f1c7ff62e38585f43867ca2b`（与仓库当前版本一致；`cmd_vel` 走可丢弃队列，全部 result 帧走 `broadcast_control`，P7 入口校验、P24 errno 收紧与 FORCE_START 僵尸分支均已加）。

### 1.10 e0 复核确认与排障指纹

- P15/P23/P13 在当前哈希下确认已修（P15 stop_event + 关 socket；P23 空 uid 拒绝启动；P13 注释与 `DEFAULT_TOPIC=cmd_vel` 一致）。
- **控制面满即断连的设计指纹**（排障时不要误判为 relay bug）：单客户端控制队列 >8 条 result 突发 → `send_control` 直接 `close()`；主机侧会看到 `status.rejected +1`（撕裂尾帧记 `bad_json`）+ `_fail("relay_closed")`，随后按 1 s 重连并复位 seq 基线。
- 控制帧可越过已入队的 cmd_vel 发出一拍；cmd_vel 自身仍 FIFO、seq 单调，不会触发 `sequence_not_increasing`。
- `close()` 幂等（`send_control` 与 `detach` 可同时调用，无双重关闭异常）。
- **P24 单实例保护（2026-11-22 追加编号；原误记为 P7）**：已实现并 **按 e0 建议收紧（静态，待容器验证）**：`:208-233` 只把 `ConnectionRefusedError`/`FileNotFoundError`/`NotADirectoryError` 与 `ENOTSOCK`/`EINVAL` 视为可清理陈旧 socket；`PermissionError`/`TimeoutError`/其它 errno → 拒绝启动并打印 errno；`AIRACE_NAV2_FORCE_START=1` 为显式逃生口（warn 后继续）；重复 `probe.close()` 已去掉。容器验证负例：① 第二个 relay 启动 → `another relay is already listening`；② 0400 socket 文件 → `errno=13` 拒绝而非删除（除 FORCE_START）；③ 陈旧 socket（上一容器退出）→ 正常清理重建。
  - **e0 最终 delta 残余（已修，静态）**：① `AIRACE_NAV2_FORCE_START` 现在同时覆盖“connect 成功”的 `else`（:226-234）：默认仍拒绝，FORCE_START=1 时 warn “forced start over a live listener”，用于接管僵尸 relay；② `os.unlink(path)` 的 `PermissionError` 等包成 `RuntimeError("cannot remove stale relay socket <path> (errno=…)")`（:240-247），不再裸 traceback。
  - **容器验证清单（e0 建议）**：僵尸监听（只 accept 不回话的 socat/python）→ 默认拒绝、FORCE_START 可接管并 warn；`chmod 700` 导出目录换用户启动 → `errno=13` 拒绝；同名普通文件 → `ENOTSOCK` 清理重建；上一容器退出后的陈旧 socket → `ConnectionRefusedError` 清理。
  - 对本次回放联调不阻塞：串行运行，上一容器退出后 socket 探测得到 `ConnectionRefusedError`，按陈旧清理即可。
- **量级合理性不在 relay 重复设限**：入口只做类型/有限性校验；距离/越界/可达性由机载 planner（`nav.set_goal` + 栅格图 + `_navigation_map_ready`/`map_pose`）负责，避免与操作员 2026-11-22“删除阶段距离限制”的现场决定冲突。
- **FORCE_START 的现场耦合（机制闭合；Q1/Q2 静态完整；测试口径部分整改）**：适配器静默看门狗（`nav2_suggestion.py`，`connect()` 重置计时与 `_last_seq`）+ **tick 每拍 `ensure_connected()`**（`host_ui/app/node.py:1608-1614`，1 s 节流、幂等）。集成测试 `test_tick_reconnects_adapter_even_when_task_paused`（`lite2_sim/tests/test_nav2_integration.py:215`）。
  - **Q1 静态完整**：`_last_rx_monotonic` 只在 init / `connect()` / reader 收帧三处写入；`set_active` 不再重置，`silent_at_send` 可达。
  - **Q2 静态完整**：停表只由 result 帧触发；复武装来自 `send_goal` 与“被接受的 cmd_vel 帧”（`validate_command` 通过后才武装，语义正确）；不存在“永不武装”窗口。
  - **Q3 已闭合（静态）**：`test_idle_zombie_connection_reconnects_before_sending_goal`、`test_terminal_result_disarms_watchdog`、`test_silent_connection_triggers_reconnect` 均改用 `silence_reconnect_s=0.2` + 真实 `sleep(0.25)`，不再写 `_last_rx_monotonic`；仅保留 `_last_connect_attempt=0.0` 时间加速器。机制证明覆盖：idle 僵尸发送、静默断连、终态停表/复武装。
  - **Q4 已加告警**：`runtime.py:276-281`，`0 < silence_reconnect_s < max(1.0, 10×stale_s)` → `nav2_motion_silence_too_short` warn，不硬钳制（保留 0.2 s 单测）。
  - **静态完整（OFFLINE-ONLY）**：relay/adapter 这条线静态审查已收敛；容器验证待机器人恢复。另一会话正在改 `node.py`（Step 4 SafetyGate），全量测试可能受并发干扰，超时不等于回归。
  - **e0 正式结案（2026-11-22）**：机制静态闭合、无运动门禁影响、等级 OFFLINE-ONLY。升档 VERIFIED 分两组：
    - 回放可补：合法 goal 被接受后的终态 result、最后一次重连之后 `last_seq > -1`、`status.age_s` 非 null、`messages` 继续增长。
    - 仅 N2/S0：`nav2_suggestion_stale`、`nav2_goal_rejected`、`last_stop.acknowledgement_scope`、`safety.output=0`、`nav2_result_expired`。
  - e0 已排除“任务通道 GOTO 激活瞬间误判僵尸”：`runtime.py:866 → _start_task → HostNode.set_goal → source.send_goal` 覆盖，且 `_send` 先重连刷新时钟，无抖动。
  - 重复下发口径不变：不加 `goal_id`，S0 断言“最终只有一个活动目标”。
- **终态看门狗停表（已修，静态）**：收到任何 result 帧 → `_watchdog_armed=False`，下一次 `send_goal` 重新武装（:81-84、:171、:253-256、:295）；避免 Nav2 终态后每 ~5 s 断连刷 `nav2_transport_event`；回归 `test_terminal_result_disarms_watchdog`。
- **waiting 遥测（已修）**：重连宽限期内 `navigation_suggestion=None`（只对 safety 下零命令），不会把“首帧未到”记成“Nav2 建议=0”。
- **重复下发口径**：不引入 `goal_id` 去重；文档承认“接管瞬间可能重复一次，Nav2 后到者为准”；S0 断言改为“最终只有一个活动目标在跑”。
- **重复下发语义（e0 预判）**：AF_UNIX 上“只发一次”不天然成立——写进僵尸连接的帧可能已在对端接收缓冲，重连重发后两条目标可能进入两个 relay 进程。当前 Nav2/relay 的“新目标取代旧目标”使净效果无害，但日志会留下两条 `nav_start`/result。**验收口径**：不断言“只发一帧”，断言“Nav2 中最多一个活动目标”；若要可证明幂等，协议加 `goal_id`（机载自增、`connect()` 不复位），relay 丢弃并回 `duplicate_ignored`。不做复杂发送确认/去重状态机。
- 现场会话报告全量 `lite2_sim 367 / host_ui 827`（其运行结果，非本会话独立复跑）；另修了 Onboard `_start_posture` 锁序地雷并加回归。
  - 语义：连接可在 ≤5 s 窗口恢复；**被暂停的 GOTO 不会自动续跑，仍需操作员重新下发**。
  - 其他观察（e0 已同步 2b）：宽限期 `poll()` 返回 `waiting=True` 零值会被遥测记成“Nav2 建议=0”，分不清“要停”与“首帧未到”；Nav2 目标终态后停止发布而本机仍 following 时，活跃看门狗会每 ~5 s 反复断连（建议用终态 `result` 帧在下次 `send_goal` 前解除看门狗）。
  - 端到端负例：idle 僵尸 → 下发目标，验证“接受却不动”是否被修掉；接管后不发新目标，仅观察 `connected` 回 True。
- **P7（goal 数值校验）已修（静态 + 回放容器负例通过）**：`cmd_vel_relay.py:283-295` 先取 x/y（必填）与 yaw（可选），缺字段/非数值/NaN/inf → `goal_invalid` 走控制窄道且不发目标；后续 `PoseStamped` 只用校验后的值。回放容器内已各试一次：`{"type":"goal"}`（缺 x/y）与 `{"x":NaN}`，均收到 `goal_invalid` result。
- 适配器新增 transport 笔记通道：`relay_closed`/`bad_json` 等以 `{"source":"transport"}` 记入 `_notes`，机载 tick 转成 `nav2_transport_event` warn（不触发门禁）；定向回归 92 passed。

本轮接线（包内，均有 `.bak_relay_20261122` 备份）：

- `run_xavier_nav2_field.sh`：创建 `/dev/shm/airace-nav2-export`（0777），增加唯一可写挂载 `--volume /dev/shm/airace-nav2-export:/field/export`；
- `nav2/run_field_replay.sh`：Nav2 bringup 后启动 `cmd_vel_relay.py`（`AIRACE_NAV2_EXPORT_SOCK=/field/export/airace-nav2.sock`，`--ros-args -r __ns:=/airace_nav2`），失败时输出 relay 日志；
- `nav2/cmd_vel_relay.py`：从仓库复制进包。

## 2. 本轮改动（均在运行包内，带备份）

| 文件 | 改动 | 备份 |
| --- | --- | --- |
| `nav2/shadow_params.yaml` | `planner_server.GridBased.allow_unknown: false → true`，与现场部署策略一致（`first_goto_20261122` 未知区可通行 VERIFIED） | `.bak_20261122` |
| `nav2/run_field_replay.sh` | 失败时输出 planner/error 行；探针超时 42→110 s | `.bak_20261122` / `.bak2_20261122` |
| `tests/nav2_field_probe.py` | 规划前等待 `planner_server`/`controller_server` 激活 + 3 s TF 预热；每候选等待 2→5 s；打印候选状态 | `.bak2_20261122` |

镜像/MPPI 校验：

```
image_id=sha256:224372d372b5...
libmppi_controller.so  a444e485ec06589f73424abcb1f3d443cb4efe9a48de9fd43bd6abd40a7af101
libmppi_critics.so     d1c6fdac4a00f36a16396333624340bd3f4d1b4538414b9d4208ac6e970ff630
```

## 2. relay 回放端到端联调（2026-11-22，PASS）

- 命令：包根 `AIRACE_NAV2_CMD_VEL_TOPIC=cmd_vel bash run_xavier_nav2_field.sh`（回放包，`--network none`，无 cmd_vel 出口），同时主机侧运行 `Nav2Suggestion` 连接 `/dev/shm/airace-nav2-export/airace-nav2.sock`。
- Nav2 侧：`map=207x211`、`cloud=27510`、`NavFn path: 32 poses`、`MPPI vx=0.009 m/s, wz=0.015 rad/s`。
- 主机适配器：`CONNECTED t=5.3–5.5`；892–974 个新鲜样本；`messages_max=12`、`rejected=0`；**`max_seq=12`（cmd_vel 接受路径已推进）**；`max_linear=0.0163–0.0164 m/s`、`max_abs_angular=0.0074–0.0151 rad/s`；`max_age_s≈0.554`（含重连宽限期的 `waiting=True` 零值样本）。
- 非法目标负例：发送 `{"type":"goal"}` 与 `{"type":"goal","x":NaN,"y":0}` → 收到两条 `{"type":"result","status":"goal_invalid"}`（控制窄道），未创建/发送目标。
- 容器退出后 `last_seq` 因重连尝试复位为 -1（正常）；**运行期 `max_seq=12` 才是 cmd_vel 接受路径的证据**，最终状态值不能作为否定依据。
- relay 日志：`relay listening on /field/export/airace-nav2.sock`；容器清理时 `rclpy.executors.ExternalShutdownException`（`rclpy.spin` 被终止，预期）。
- 证据：`relay_integration.log`（v3）、`relay_integration_pass_v2_invalid.log`、`relay_integration_pass_v1.log`。等级：**VERIFIED（回放容器内：连接 + 协议 + 入口校验 + 传输故障观测；无合法目标闭环、无运动）**。
- 边界：回放包、`cmd_vel` 最终话题、主机 probe 而非运行时 tick；不等同实时影子或运动验收。门禁类 result（`goal_rejected`/`action_server_unavailable`）仍需单独容器负例（relay-only 或停 Nav2）或 N2 真实目标触发。
- 已完成：非法目标 `goal_invalid` 负例（缺 x/y 与 NaN 各一条 result）；cmd_vel 接受路径 `max_seq=12`；传输故障观测 `relay_closed`。
- 仍待：容器四场景负例（僵尸/FORCE_START、`chmod 700`、同名普通文件、陈旧 socket）、合法目标的终态 result、实时影子（pose_gate 放开后）、运动接管 + S0（`nav2_suggestion_stale`/`nav2_goal_rejected`/`last_stop.acknowledgement_scope` 只能在 N2/S0 取）。
- 前两次 relay 失败日志保留：`relay_integration_af_inet_bug.log`、`relay_integration_rclpy_clients_bug.log`。

## 4. 实时影子（live 输入，2026-11-22）

- 命令：包根 `run_xavier_nav2_field.sh live`（live 输入 + relay，`--network none`，无运动）；主机适配器同时连接 socket。
- 输入：`map=484x191`、`cloud=28026 points`、`local=120x120`、`global=484x191`；机器人 `(-0.351, 0.010)`，grid row=99 col=235。
- **走廊近场 costmap**（±30 格）：`traversable=884`、`occupied_or_inscribed=347`、`unknown=201`。
- Nav2：`NavFn path: 35 poses`；`MPPI vx=0.040 m/s, wz=-0.109 rad/s`（非零）。
- 主机适配器：`CONNECTED t=6.1`；`messages_max=6`；`max_seq=6`；`rejected=0`；`max_linear=0`（非零 cmd_vel 可能发生在适配器连接前，需下一轮用 relay 合法目标复核）；两条 `goal_invalid`；容器退出 `relay_closed`。
- 边界：`motion_source=custom`、`nav2_motion.enabled=false`；未连 8720/WS、未发运动。等级：**VERIFIED（live 影子：真实传感器规划 + MPPI 输出；无运动）**；relay 非零捕获与走廊宽度/障碍距离待补。
- 证据：`relay_live_shadow.log`。

## 5. 复现

```bash
cd /home/ysc/airace_p6_onboard/releases/nav2-slam-field.yhNyjRBN
sudo bash run_xavier_nav2_field.sh          # 回放影子（本次 PASS）
sudo bash run_xavier_nav2_field.sh live     # 实时影子（本次 BLOCKED：定位跳变）
```

## 4. 下一步（按依赖顺序）

### 2026-11-22 双方共识（现场会话 airace-clean-2b）

- 回放影子 PASS 是 Nav2 轨道第一个 **VERIFIED（影子、无运动）**。
- 实时影子的 5 m 跳变与现场标定时观测到的 12 m 跳变同源：`map→odom` 被图修正重写后 ingress 直接采信。
- 共同关键路径：`lite2_sim/hardware/pose_gate.py`（有界校正纯函数：单步 >0.5 m / 10°、N=2 为 suspect、越界输出 `localization.valid=False`），先影子观测一轮；ingress 采信与接线由现场会话负责。
- **定位门禁接好并放开前，不重跑实时影子。**
- 参数对齐（`vx_max` 0.5–0.6、`allow_unknown` true）在重跑实时前完成；探针速度界（当前 0.301）需同步修改。
- 点云被 TF 缓存丢弃的问题与位姿门禁、RTC/时钟一起排查。
- 现场会话的 Nav2 速度出口（适配器 + 容器中继 + 双闸 + `motion_source`）离线测试 9/10 通过；完成后提供 relay 启动参数与 socket 路径，下次影子运行可顺带做端到端联调（仍 `--network none`，socket 走 `/field/export` 可写挂载）。

1. **定位/建图一致性**：现场会话确认 12 m 位姿跳变的来源（hdl_graph_slam 图修正 / TF 域 / RTC 跳变），恢复后再跑实时影子；影子期间记录 `map` 尺寸、`map→base_link` 跳变、近场 occupied 计数。
2. **输入桥时间戳**：为 `live_inputs.py` 增加端到端年龄与 TF 窗口诊断，消除点云 `Message Filter` 丢弃。
3. **参数对齐后再 A/B**：`vx_max` 0.30 → 0.5–0.6（现场标定：0.30→0.23、0.60→0.37、1.00→0.36 m/s），`allow_unknown` 与现场一致；探针速度界随参数更新。
4. **运动接管**：由现场会话实现 `cmd_vel_relay.py` / `nav2_suggestion.py` / `node.py` 双闸（`nav.motion_source` / `nav2_motion.enabled`），仍走既有 SafetyCore/execution_guard/桥租约；之后按 S0 低速验收。影子通过不等于运动验收。