# F:\airace_clean 架构审计

- 审计日期：2026-11-19
- 范围：当前工作区 `F:\airace_clean`；只读静态审计，不修改实现。
- 基线边界：`F:\airace` 是旧基线，明确禁止修改；当前审计未读取或写入该目录。
- 结论状态：机载导航与任务服务已存在，但仍复用 Host UI 的后端对象和导航源码；已部署架构为影子候选，不具备实际运动输出授权。此结论不等同于目标 Xavier 的 Python 3.6.9 兼容性或实机运动验收。
- **2026-11-25 变更注记**：Nav2 影子轨道已按用户决定下线——`lite2_sim/nav2/`、`nav2_motion` 配置、运行时 nav2 分支与相关测试均已移除；可复用的建议通道客户端更名为 `lite2_sim/onboard/planner_suggestion.py`（`PlannerSuggestion`），仅服务 TEB。本文其余章节保留 2026-11-19 快照语义，涉及 Nav2 的描述按历史记录阅读。

## 1. 真实调用链

### 1.1 现有 Host UI 点目标链路

1. 地图点击：`host_ui/web/map.js` 的地图拾取回调到 `host_ui/web/app.js` 的 `mapView.onPick`，做控制权限和目标范围检查后只设置 `state.pendingGoal`；用户按前往按钮后 `goToGoal()` 才提交。
2. 请求路由：普通 Host UI `goToGoal()` 调 `POST /api/goal`；机载终端调 `submitOnboardTask("GOTO", {x,y})`，并附带 `task_id`、`command_id`，请求 `POST /api/tasks`。
3. 服务端权限与导航：`host_ui/app/server.py::api_goal`、`api_submit_task` 和 WebSocket 的 `dispatch_client_message` 检查操控权后调用节点方法。普通链路 `HostNode.set_goal` → `_submit_goal` → `PointNavigator.set_goal` → `plan_path`。机载链路 `OnboardNode.submit_task` → MissionLedger 幂等执行 → `OnboardNode._start_task` / `set_goal`，最终仍复用上述 HostNode/PointNavigator 方法。
4. 规划与路径：`host_ui/app/nav.py::plan_path` 以 `GridMap`、地图坐标起点/终点规划路径；A* / 障碍膨胀 / 视线简化由本地 `nav.py` 负责，Pure Pursuit 追踪函数由 `navigation_core.pure_pursuit` 提供。配置 `shared_core_enabled` 时，规划还进入 `navigation_core.exploration_grid`。路径存在 `PointNavigator` 状态中，经 `HostNode.plan_preview`、snapshot/广播的 `nav.path` 到 `host_ui/web/app.js`，再由 `host_ui/web/map.js::setPath` 绘制。
5. 命令生成与门禁：`HostNode.tick` 调导航更新，生成速度建议，交 `SafetyCore.tick` 做急停、状态/链路/模式/操作者超时和速度/加速度限幅，之后调用 `transport.send_velocity`。Host UI 服务控制循环见 `host_ui/app/server.py`；Node 的核心循环见 `host_ui/app/node.py::tick`。
6. 当前真实输出分支：普通 `ssh_ros` / ROS transport 最终发布 `/airace/cmd_vel`，机载 `lite2_sim/hardware/lite2_live.py` 订阅后再由 `execution_guard`、厂商 SDK UDP 桥执行。厂商 UDP transport 则可直接向机器人发包，属于另一高风险链路。机载 onboard 分支调用 `ShadowRosTransport.send_velocity`，其实现调用 `guarded_velocity` 生成候选 JSON，但 `motion_output_enabled=False`、没有 SDK publisher；候选经 Unix socket 回到 `lite2_sim/hardware/onboard_ros_ingress.py`，只发 `/airace/onboard/candidate` 诊断话题，不能驱动机器人。

### 1.2 onboard 对 HostNode 的直接依赖（核心耦合）

`lite2_sim/onboard/runtime.py` 顶层导入 `host_ui.app.config.Config`、`host_ui.app.node.HostNode`，`class OnboardNode(HostNode)`。初始化调用 `super().__init__`，多个运行路径显式调用 `HostNode.stop_all/start_exploration/set_goal/_exploration_tick/tick/snapshot`。因此机载服务运行时必须带上 `host_ui` 包和它的大量 UI 后端模块；它不是目前可独立发布的导航包。虽然 `host_ui/app/node.py` 本身不依赖 FastAPI，但其状态聚合、安全控制、地图、录制、transport 工厂、Explorer 和导航职责仍聚在一个 HostNode 中。

另一个强耦合是源码级共用：`host_ui/app/nav.py` 通过 `Path(__file__).resolve().parents[2] / "lite2_sim/controllers/sensor_capture"` 改写 `sys.path`，导入 `navigation_core.*`；`host_ui/app/node.py` 又动态导入同一 `navigation_core.pure_pursuit` 计算算法指纹。onboard 沿 HostNode → PointNavigator 复用此路径。共享源码避免算法复制，但以仓库布局、Python 导入路径和同一版本升级为隐式契约。

### 1.3 前端/机载服务拓扑

`host_ui/onboard_terminal.py` 不是导航运行时；它启动原 `host_ui.desktop` 并通过 SSH 本地端口转发访问 Xavier 的 8720。工作区有两种不同机载入口：`lite2_sim/onboard/__main__.py` 用 `create_app(..., node_factory=OnboardNode)` 在 8720 提供 HTTP/WS；但仓库中的 `lite2_sim/hardware/airace-onboard-navigation.service` 的 `ExecStart` 调 `run_onboard_navigation.sh`，后者运行 `python3 -m lite2_sim.onboard.runtime_node`，只跑 tick/status IPC loop，不创建 HTTP/WS server。不能据此认定 systemd 当前导航服务同时满足 onboard_terminal 所需的 8720 API；必须核对实际部署服务组合。保留原 GUI 已有入口代码，但 GUI Remote API 与 systemd runtime 的端到端连通性未被静态代码证明。

## 2. 跨模块导入、共享状态与路径依赖

### 2.1 主要跨模块 import 清单

| 调用方 | 被依赖模块/符号 | 依赖性质与影响 |
|---|---|---|
| `lite2_sim/onboard/runtime.py` | `host_ui.app.config.Config`, `host_ui.app.node.HostNode` | 继承和显式父类方法调用；最大边界耦合，拆分时必须先让运行时不再要求导入 HostNode。 |
| `lite2_sim/onboard/runtime.py` | `navigation_core.race_stages`, `.rescue` | 共享导航核心包中的任务/视觉算法；包内算法职责混合。 |
| `lite2_sim/onboard/transport.py` | `host_ui.app.transports.base.Transport`, `.ros1.frame_from_state_payload`, `host_ui.app.types.GridMap` | transport 继承与状态解析共用；与 UI 包绑定。 |
| `host_ui/app/node.py` | `.config/.explore/.nav/.paths/.recorder/.state/.transports/.types/.build_identity` | HostNode 聚合全部运行时职责；实例共享 map/frame/safety/nav/explorer/operator 状态。 |
| `host_ui/app/nav.py` | `navigation_core.pure_pursuit`；可选 `sim_frontier_port`、`exploration_adapters`、`exploration_grid` | 导航/探索共享算法；路径经硬编码目录插入 `sys.path` 加载。 |
| `host_ui/app/explore.py` | 可选 `navigation_core.sim_frontier_port.SimPortedExplorationPlanner`、`exploration_adapters.HostExplorationAdapter` | 通过配置选择实现；默认仍是 `host_ui.app.explore.ExplorationPlanner`。 |
| `host_ui/app/transports/ros1.py` | ROS1 消息、`rospy`（延迟导入） | ROS message 与 Host `Frame/GridMap/Transport` 转换适配。 |
| `host_ui/app/server.py` | `HostNode`、Config、transport、web 静态资源 | API/WS 直接面向具体 HostNode，业务调度和 HTTP 服务耦合。 |
| `host_ui/desktop.py` | `host_ui.app.server`、打包资源与桌面服务生命周期 | PyInstaller/EXE 入口不可随意改动。 |
| `lite2_sim/hardware/onboard_ros_ingress.py` | ROS Melodic 消息及 Unix socket JSON 协议（不导入 Python 3 runtime） | Python 2/3 兼容入口隔离 ROS 与导航进程，映射话题并转发 IPC。 |
| `lite2_sim/onboard/runtime_node.py` | Host Config、OnboardNode、IPC payload | Python 3 机载入口；20Hz 默认 tick 和 5Hz 状态/路径输出。 |
| `lite2_sim/scripts/run_onboard_navigation.py` | runtime_node 入口包装 | roslaunch 可执行脚本。 |

`navigation_core` 不通过 Python import 访问 GUI，但本身同时包含纯算法、仿真/执行适配、竞赛阶段、感知/救援算法等，当前边界比“纯共享算法库”更宽。不得因为目录叫 core 就假设各文件都能在 Xavier 的目标解释器独立使用。

补充范围说明：下表是运行时主链路内部包边界的生产代码 import 清单（排除标准库、第三方依赖、tests、vendor 和离线分析工具）；它覆盖本次 GUI、Mission、Navigation、Exploration、Perception、Mapping、Control/ROS Adapter 的直接依赖，不声称列出整个 4500+ Python 文件工作区中的所有 imports。按这一定义，Host UI 内部直接依赖为：`build_identity→paths`；`explore→types, nav`；`mapstore→types`；`map_identity→types`；`navigation_shadow→config, explore, nav, state`；`node→config, explore, exploration_completion, nav, paths, recorder, state, transports, build_identity, types`；`recorder→paths`；`state→types`；`transports.base→types`；`transports.mock→mapstore, types, transports.base`；`transports.ros1→mapstore, protocol, types, transports.base`；`transports.ssh_ros→transports.base, transports.ros1, mapstore, paths`；`transports.vendor_udp→protocol, types, transports.base`；`server→config, node, explore, paths, transports`。`transports.ssh_ros_stream.py` 是独立远端 ROS 进程入口，直接导入 ROS/Python 第三方包，不导入 `host_ui.app`。机载包内部直接依赖为：`onboard.__main__→host_ui.config, host_ui.server, onboard.runtime`；`onboard.runtime→host_ui.config/node/transports.base/transports.ros1/types, onboard.missions/transport/recorder/rescue_observation, navigation_core.race_stages/rescue`；`onboard.runtime_node→host_ui.config, onboard.runtime/transport`；`onboard.transport→host_ui.transports.base/ros1/types, lite2_sim.hardware.execution_guard`；`scripts.run_onboard_navigation→标准库并 exec runtime_node`。ROS ingress 是独立 Python/ROS 进程，只以 IPC schema 与 runtime 相连。延迟导入 `host_ui/app/nav.py` 的 `navigation_core.sim_frontier_port`, `exploration_adapters`, `exploration_grid` 以及 `host_ui/app/node.py` 的 `navigation_core.pure_pursuit` 已列在上表。

| 状态 | 当前所有者 | 跨边界使用方式 | 风险/治理要求 |
|---|---|---|---|
| `HostNode` 单实例的 `frame/map/scan/nav/safety/explorer` | `host_ui/app/node.py` | API、WS、control loop、transport 回调均读写同实例；Node 内锁保护部分状态 | 后续用明确的输入快照/状态更新接口；迁移期间避免双控制循环。 |
| 操作者租约/心跳、急停、控制权限、arm/execution 状态 | HostNode/SafetyCore/机载 execution guard | UI 命令经 server gate；机载数据从 execution ROS topic/IPC 送入 | 实机控制权限必须唯一、可撤销；失联必须在机载端停车。 |
| MissionLedger tasks/commands/active_task_id | `lite2_sim/onboard/missions.py` | REST/API 与 ROS task ingress 同一任务实例 | command_id 幂等、重启标记 interrupted；禁止重复执行未确认的运动任务。 |
| `OnboardNode` 的任务、观察、检测队列、阶段状态 | `lite2_sim/onboard/runtime.py` | Tick、IPC callback、UI snapshot 共享线程状态 | 队列有界，所有运动相关更新经同一安全状态机。 |
| 机载 IPC sequence、连接 generation、待处理 map/candidate/diagnostics | `lite2_sim/onboard/transport.py` | Unix socket 双向 JSON line | schema/序号/时间域/大小/连接失效行为属于通信契约。 |
| ROS ingress map/cloud/TF 缓存与候选 | `lite2_sim/hardware/onboard_ros_ingress.py` | ROS callback → 有界/coalesced queue → socket；反向 candidate/status/path → ROS | source timestamp、TF 新鲜度、socket 断开候选归零均需留在 ingress 契约。 |

静态扫描未发现 Python 全局单例式控制状态作为主要耦合；耦合主要来自一个 HostNode 聚合对象、模块级路径/配置常量、ROS 全局话题名以及 ingress 的模块级入口配置。

### 2.3 ROS 话题、Service、Action

| 话题/服务 | 类型 | 当前发布者 → 订阅者 / 使用方 | 用途与限制 |
|---|---|---|---|
| `/airace/state` | `std_msgs/String` JSON | `lite2_live.py` → Host ROS/SSH stream、onboard ingress | 厂商状态/里程计类状态帧。 |
| `/airace/execution` | `std_msgs/String` JSON | `lite2_live.py` → Host stream、onboard ingress | 执行 guard、armed/mode/control 状态。 |
| `/airace/raw_packet` | `std_msgs/String` | `lite2_live.py` → UI telemetry stream | 诊断/原始包；不作导航控制输入契约。 |
| `/projected_map`（Host 默认 `/map`，onboard ingress 默认参数需以部署配置确认） | `nav_msgs/OccupancyGrid` | SLAM/map pipeline → ROS adapters | 地图；map frame、origin、resolution、stamp 需要一致。 |
| `/odom` | `nav_msgs/Odometry` | SLAM/driver → Host ROS/onboard ingress | 里程计位姿与速度。 |
| `/hdl_graph_slam/odom2pub`、`/hdl_graph_slam/read_until` | `TransformStamped`、`Header` | SLAM → onboard ingress | 原始 map→odom 校正和 graph 活动新鲜度证据。 |
| `/rslidar_points` | `sensor_msgs/PointCloud2` | LiDAR → ingress/obstacle processing | 雷达有效性/时戳；实际 obstacle gate 独立验收。 |
| `/camera/depth/image_rect_raw`（onboard ingress 默认，可配置） | `sensor_msgs/Image` | RealSense → onboard ingress | 深度新鲜度用于安全 guard。Host SSH stream 还订阅 `/camera/aligned_depth_to_color/image_raw`。 |
| `/camera/color/image_raw`、`/camera/color/camera_info` | `sensor_msgs/Image`、`sensor_msgs/CameraInfo` | RealSense → rescue vision (`run_rescue_vision.py`) | 视觉输入；topic 由 ROS param 配置，`/camera/color/image_raw` 也被 Host SSH stream 订阅。 |
| `/camera/aligned_depth_to_color/image_raw`、`/camera/depth/image_rect_raw` | `sensor_msgs/Image` | RealSense → Host stream / onboard ingress / lite2_live vision observer | 不同进程使用不同深度 topic，需按部署参数确认。 |
| `/temperature` | `std_msgs/Float32` | telemetry ROS publisher → Host SSH stream | UI 诊断遥测。 |
| `~status`（节点私有名） | `std_msgs/String` | rescue vision → 诊断端 | YOLO运行状态。 |
| `/airace/cmd_vel` | `geometry_msgs/Twist` | SSH/ROS Host transport → `lite2_live.py` | **现有真机运动控制话题**；onboard 影子服务不得发布。 |
| `/airace/depth_received` | `std_msgs/Float64` | Host stream/bridge → `lite2_live.py` | 深度心跳，仅证明数据到达，不能代替有效障碍制动。 |
| `/airace/obstacles` | `std_msgs/String` | `obstacle_sensor_node.py` → `lite2_live.py` | obstacle safety input。 |
| `/airace/onboard/task` | `std_msgs/String` JSON | 任务客户端 → ingress → Unix IPC → OnboardNode | 新任务命令入口。当前 ROS ingress 不直接返回 task service ack；观察任务状态/command result 走 UI API/状态快照。 |
| `/airace/onboard/heartbeat` | `std_msgs/String` JSON | UI/外部 operator → ingress → runtime | 操作者新鲜度；具体生产者需按部署核验。 |
| `/rescue/detections` | `std_msgs/String` JSON | `lite2_sim/scripts/run_rescue_vision.py` → ingress | YOLO/视觉检测候选；不是直接控制命令。 |
| `/airace/onboard/candidate` | `std_msgs/String` JSON | ingress → 诊断/观察端 | shadow 速度候选，`motion_output_enabled=false`。不得接入 SDK。 |
| `/airace/onboard/ingress_status` | `std_msgs/String` JSON | ingress → 诊断端 | ROS/IPC 输入健康。 |
| `/airace/onboard/status` | `std_msgs/String` JSON | ingress → UI/诊断端 | 导航/任务状态。 |
| `/airace/onboard/path` | `nav_msgs/Path` | ingress → RViz/UI | 诊断路径显示，不是执行器命令。 |
| `/airace/acquire`, `/prepare`, `/disarm`, `/stand`, `/lie`, `/estop`, `/reset_estop`, `/release`, `/detach`, `/claim` | `std_srvs/Trigger` | `lite2_live.py` 服务端 → Host transport 调用 | 当前执行层能力与权限/姿态/急停服务。新 Onboard shadow 侧无 arm/service 发布权。 |
| ROS Action | — | 未发现本导航链路的 ROS Action 调用 | 当前 goal/task 由 HTTP/WS/JSON IPC 驱动，并非 move_base action。 |

**检查边界：**这里列出代码中与 Host/onboard/控制最相关的话题和服务，不宣称覆盖整个工作区 vendor ROS 树。修改 ROS 名称前必须通过 `rosnode/rostopic` 部署图核对真实节点；当前审计未连接机器人。

### 2.4 通信协议与入口

- 浏览器 HTTP API：`host_ui/app/server.py` 提供 `/api/goal`、`/api/tasks`、`/api/tasks` GET 等；JSON 请求/响应。WebSocket `/ws` 使用 `{type, ...}` 消息、操控权 gate、状态广播；前端导航状态为 `nav`，操控命令含 `goal`、`nav_cancel`、`task` 等。
- onboard 任务信封：`host_ui/web/app.js::submitOnboardTask` 使用 `command`、`task_id`、`command_id`；命令至少包含 START/GOTO/PAUSE/RESUME/CANCEL 等（能力接受状态须以 runtime 实现为准）。Mission ledger schema `lite2-onboard-tasks-v1`，命令按 ID/digest 去重。
- onboard ROS ↔ runtime IPC：Unix domain stream socket，JSON Lines；schema `lite2-onboard-ipc-v1`，字段 `schema/type/data/sequence/received_monotonic_s`。输入类型 `state/execution/map/localization/sensors/heartbeat/status/task/detection`；输出 `candidate/navigation_status/navigation_path`。Socket 默认 `/tmp/airace-p6-ingress.sock`，权限 0600，单连接，序号单调，消息限制；map 使用替换式队列、任务使用队列。时间戳使用本机 monotonic 域并同时保留 ROS source stamp/age。
- Host ↔ Lite2 vendor UDP：`host_ui/app/protocol.py` 编解码厂商 V1.2.3；`host_ui/app/transports/vendor_udp.py` 发控制/收状态。常量、端口与字节帧是设备协议，需用其契约/测试维护，不能拿 JSON IPC 替代。
- SSH ROS stream：Windows/UI 经 SSH 启动/访问 `host_ui/app/transports/ssh_ros_stream.py`，将 ROS 状态及服务/速度消息转成既有传输层语义；`host_ui/app/transports/ssh_ros.py` 管理 SSH 连接/流。与 onboard terminal 的 SSH 端口转发用途不同。
- 入口：`host_ui/run.py`（浏览器/服务）、`host_ui/desktop.py`（EXE UI）、`host_ui/unified_desktop.py`（统一桌面启动器）、`host_ui/onboard_terminal.py`（原 UI SSH 转发）、`lite2_sim/onboard/runtime_node.py`（机载 Python 3 控制/任务 loop）、`lite2_sim/hardware/onboard_ros_ingress.py`（ROS Melodic ingress）、`lite2_sim/scripts/run_onboard_navigation.py`（roslaunch wrapper）、`lite2_sim/hardware/lite2_live.py`（SDK/ROS 执行桥）。
- 相对路径：`host_ui/app/paths.py::resource_root/data_root` 区分源码/PyInstaller 解包资源和可写数据目录；`HostNode._resolve_path` 将相对配置路径拼到仓库根。onboard shell 脚本通过脚本位置解析 source root 并设置 `PYTHONPATH`；launch 默认从 catkin `find lite2_sim` 推导 config/ledger。`runtime_node` 会对 ledger `Path.resolve()`，相对路径因此受当前工作目录影响；部署时须显式传绝对路径或约定 service WorkingDirectory。`host_ui/app/nav.py` 依赖从文件位置推导 `navigation_core` 路径。EXE spec/资源收集路径是兼容约束。

## 3. 耦合矩阵与目标边界

### 3.1 当前耦合矩阵（H 高、M 中、L 低）

| 生产者 ↓ / 消费者 → | GUI/Web | Mission | Navigation | Exploration | Perception | Mapping | Control Adapter | ROS Adapter | Contracts |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| GUI/Web (`web`, `desktop`, `server`) | — | H：HostNode/task API | H：goal→Node | H：exploration commands/state | M：sensor/detection UI | M：map upload/view | H：arm/teleop/stop endpoints | M：通过 Node transport/SSH stream | M：JSON shape/API 隐式定义 |
| Mission (`onboard/runtime`, `missions`) | H：给 UI 快照/API | — | H：继承 HostNode 并直接调用 PointNavigator | H：父类状态机 | M：检测队列/救援算法 | H：读取 Node map | H：SafetyCore + shadow transport | H：继承 ROS transport types | M：ledger/IPC schema 部分定义 |
| Navigation (`app/nav`, `navigation_core`) | M：路径和状态被 UI 展示 | M：Mission 调 set_goal/tick | — | M：共用规划几何 | M：消费传感器健康状态（外围 gate） | H：直接吃 GridMap | H：命令建议流入 SafetyCore | M：通过输入适配间接读 ROS | M：多种 config flag/结构约定 |
| Exploration (`app/explore`, Node state machine, shared core) | H：开始/暂停/预览 | H：Mission 复用父类逻辑 | H：目标转成 PointNavigator goal | — | L | H：读取整图并 mark visited | H：速度复用导航/SafetyCore | L（经地图数据） | M：结果/完成条件在实现中 |
| Perception (`run_rescue_vision`, detectors) | M：图像/目标显示 | H：detection 经 IPC 进 RescueMission | M：目标定位可能变导航任务 | L | — | L | L（必须禁止感知直控） | H：ROS Image 输入/String 输出 | M：detection JSON |
| Mapping (`ROS SLAM`, map adapters) | H：map 显示/上传 | M：runtime map readiness | H：规划 GridMap 输入 | H：frontier 输入 | M：传感器/TF 输入 | — | H：地图/定位健康是运动准入 | H：ROS map/odom/TF | M：frame、stamp、occupancy |
| Control Adapter (`Transport`, `SafetyCore`, `lite2_live`) | H：UI 命令触发 | H：Mission 请求启动/停止 | H：消耗速度建议 | H：间接输出 | 禁止直接依赖 | M：读定位/传感器健康 | — | H：Twist/Trigger/厂商 UDP | H：权限/限幅/心跳契约 |
| ROS Adapter (`ros1`, `onboard_ros_ingress`) | M：UI 展示ROS数据 | H：task/heartbeat/vision IPC | H：map/odom输入 | M：map输入 | H：Image/detection | H：SLAM数据入口 | H：现有命令桥接（新机载当前 shadow） | — | H：topic/type/QoS/时钟 |
| Contracts | M | H | H | M | M | H | H | H | — |

高耦合不表示此刻所有模块都应拆文件。最低侵入边界建议为：

### 3.2 模块职责与依赖方向

| 模块 | 职责 | 允许依赖 | 不应承担 |
|---|---|---|---|
| GUI | 保持原 web/desktop/EXE；输入操作者意图、渲染 map/path/status、处理连接状态 | Mission API client、Contracts、只读诊断数据 | 算法执行、ROS import、直接生成厂商包 |
| Mission | 任务 ID/command ID 幂等、任务生命周期、暂停/恢复/取消、任务日志 | Navigation、Exploration、Perception 结果、Contracts、安全能力接口 | UI 静态资源、ROS message 类型、绕过 control gate |
| Navigation | 地图/pose → path → velocity suggestion；沿用已有 A*/Pure Pursuit | Contracts（GridMap/Pose/Path/Velocity）、Mapping 输入、Control 提供的安全状态 | ROS、HTTP、GUI、厂商协议/SDK |
| Exploration | frontier 选择、访问记忆、完成/失败策略；输出普通 Navigation goal | Navigation contracts、Map snapshot、Mission 控制 | 直接速度输出或控制 SDK |
| Perception | 图像/深度输入→带时间戳/置信度的目标 observation | ROS Adapter 或 replay source、Contracts | 发布运动命令/改变控制权限 |
| Mapping | SLAM 外部运行；归一 OccupancyGrid/pose/TF 健康为地图快照 | ROS Adapter、Contracts | 直接持有导航任务或发布速度 |
| Control Adapter | 单一运动授权门、SafetyCore/硬门禁、速率/加速度限幅、失联零速、急停；唯一允许调用 actuator | Navigation velocity suggestion、Mission intent、状态/健康 Contracts、ROS Adapter 或设备驱动 | 规划、GUI、任务推断 |
| ROS Adapter | 具体 ROS Melodic topics/services/message ↔ Contracts 转换；兼容 Python/ROS 边界 | ROS 消息、Contracts、IPC transport | Mission 策略、导航算法、并行的 SDK 控制权 |
| Contracts | 小而稳定的 DTO/枚举/协议版本：Goal、TaskCommand、Pose、Grid、Path、VelocityCandidate、Health、Ack | 标准库/Python兼容数据结构 | 通用事件总线、插件框架、DI 容器等无具体需要的抽象 |

**目标依赖方向：**GUI → Mission API → Mission → Navigation/Exploration；Navigation → Contracts；Perception/Mapping → ROS Adapter → Contracts；Control Adapter 订阅唯一候选并读取健康/权限，最终唯一拥有真实 actuator 写权限。当前 Python 3 UI/Mission/Navigation 目标与 ROS Melodic ingress（Python 2）之间可继续保留 Unix IPC，不应强求将 ROS 导入 Python 3.6 进程。

## 4. 可复用、需修改、禁止修改

### 可复用（须通过阶段门槛后接入）

- 原 GUI/Web/desktop：`host_ui/web/*`、`host_ui/desktop.py`、`host_ui/unified_desktop.py`、现有 PyInstaller spec 和安装脚本；目标是继续调用旧有 URL/API 语义或兼容 client。
- Host 导航算法和数据适配：`host_ui/app/nav.py` 的 GridMap 坐标换算、A*、路径平滑、地图变更重规划、Pure Pursuit 接入；`lite2_sim/.../navigation_core/pure_pursuit.py` 与已选定的 `exploration_grid.py` 等纯算法。共享核心先锁版本/哈希再逐步消除路径耦合。
- `MissionLedger` 的持久化、幂等 command_id、重启中断标记；`OnboardNode` 中任务状态逻辑需先与 HostNode 分离才能独立复用。
- ROS ingress 时间戳/TF 健康判断、受限队列和 JSONL Unix socket 机制；按契约测试后可作为 ROS Adapter 基础。
- `SafetyCore` 与 `execution_guard` 中独立可测的急停、超时、限速/姿态/权限约束；必须确保机载落点具备独立停车和单一控制权。

### 必须修改（阶段性、非本次改动）

- `lite2_sim/onboard/runtime.py` 对 `host_ui.app.*` 的继承依赖：将机载 Mission/Runtime 所需的状态和调用收敛到最小接口；不可直接把整个 `HostNode` 拷贝成第二份。
- GUI/API 对具体 `HostNode` 类型的依赖：增加兼容的 Mock/Remote adapter 路由，使 UI 同一页面可连接本地 mock 或远端 Mission API。
- `host_ui/app/nav.py` 对仓库绝对布局与 `sys.path` 注入的依赖：明确共享核心位置/打包资源解析，保留 EXE 内导入可用性。
- 当前 Control 与 runtime 双重主体间的安全和任务权限契约：明确谁拥有运动锁、谁提供急停、失联时机载本地归零；此项必须经过人工授权真机验收前始终处于 shadow。
- 目标平台兼容性：目标为 Ubuntu 18.04/ROS Melodic/Python 3.6.9，而当前注释/部署记录为 Xavier Python 3.10。源码可见 `from __future__ import annotations`、`X | None`、内置泛型等语法/运行时依赖，不能据此宣称 Python 3.6 可运行；需要单独的版本扫描和真实环境依赖锁定，且不得升级 ROS。

### 明确禁止

- 不修改 `F:\airace`，不删除旧工程，不重写 GUI，不重写导航算法，不升级 ROS，不做破坏性 Git 操作。
- 不在影子迁移阶段连接新导航候选到 `/airace/cmd_vel`、厂商 UDP 或 SDK；不自动发送任何真机运动指令。
- 不允许感知、探索或 Navigation 绕过 Control Adapter/SafetyCore/机载 `execution_guard`；不允许仅靠 UI 急停/Windows 停车保证安全。
- 未验证完整回退包、旧 EXE 启动和接口兼容前，不覆盖 EXE 配置、spec、资源、安装目录或现有运行入口。

## 5. 关键风险与未验证项

1. **运行时版本风险：**当前 onboard 部署文件和架构记录描述 Python 3.10；目标约束写 Python 3.6.9。现代码有 3.7+ / 3.9+ 语法和类型注解特征。此审计没有在 Python 3.6.9 执行编译/导入；这是独立服务落地前置阻塞项，方案不能承诺代码现状可跑。
2. **控制权交接风险：**当前新机载运行时明确 `motion_output_enabled=False`。要真机控制需处理旧 Host SSH stream 与新机载控制循环的原子所有权切换、SDK 心跳、零速确认和故障回退。P6 文档 `docs/subsystems/onboard/CONTROL_AUTHORITY_AUDIT.md` 也指出 obstacle guard 部署/SDK stop confirmation/控制权原子交接仍待验收。
3. **定位/时间风险：**ingress 基于 ROS source stamp、monotonic receipt、map→odom correction 以及 graph activity 判断有效性。TF 时序不正确将导致路径看似有效但地图定位失效；安全策略须 fail-closed。
4. **现有性能/兼容风险：**HostNode 大对象、锁、线程、录像、HTTP/WS 的假设会带入独立导航服务；同步拆边界容易改变行为。按阶段 shadow diff，不能一把重构。
5. **协议漂移风险：**UI JSON、REST/WS、IPC JSONL、ROS topic、厂商 UDP 各有版本语义；先记录样例/字段/单位/frame/time domain，再加兼容测试。
6. **路径/打包风险：**`Path(__file__)`、当前目录、catkin `find`、PyInstaller `_MEIPASS` 与 LocalAppData 的资源/写目录逻辑不同；EXE 可能在源码开发正常但打包时丢共享核心、网页静态文件或配置。
7. **审计限制：**本次为静态工作区审计，未运行测试、未连接 ROS master、未查看实时 node graph、未检查外部安装版 EXE；文中部署/硬件现状以仓库源和已有审计记录为证，不构成当前 Xavier 状态证明。



