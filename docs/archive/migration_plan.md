# F:\airace_clean 增量迁移方案

- 状态：审计方案，未实施；本次只创建本文与 `docs/design/architecture_audit.md`。
- 目标：保留现有 Windows EXE/GUI，使 Xavier（Ubuntu 18.04、ROS Melodic、Python 3.6.9）可独立承载任务/导航/探索，最终可在人工授权后驱动真实 Lite2。
- 不变量：不改 `F:\airace`，不升级 ROS，不重写 GUI/导航算法，不破坏可用 EXE，不删除旧工程；任何真机运动都必须具备急停、失联停车、限速和权限检查。阶段 1–3 仅 mock/replay/shadow，绝不发布运动控制。

## 1. 迁移次序与阶段门

按顺序推进；阶段之间保留可工作的旧入口和可回退部署包。每阶段先在当前工作区独立验收，只有满足退出条件才进入下一阶段。

### 阶段 0：审计基线与可回退包

**目的：**固定原 GUI/EXE、代码与接口基线，避免架构治理误伤既有可用交付。

**修改文件：**本审计交付仅有 `docs/design/architecture_audit.md`、`docs/archive/migration_plan.md`；如未来执行阶段 0，新增单独的基线/清单记录，不覆盖程序文件。

**验收：**记录 git commit/status、EXE 文件哈希与启动截图/日志、配置与地图样例、Python/依赖版本、ROS graph/topic/service 快照；回退包在隔离目录验证可启动。核对目标 Xavier Python 3.6.9 和当前软件语法/依赖兼容性，列出无法运行的具体模块。

**回退：**无需代码回退；恢复原 EXE/config 的只读副本。

### 阶段 1：先恢复并锁定现有 GUI

**目的：**先保证原 Windows GUI、导航显示与原运行方式继续可用，建立不依赖机载重构的稳定点。

**候选修改文件（仅修复证据确认的现有问题）：**`host_ui/desktop.py`、`host_ui/unified_desktop.py`、`host_ui/app/paths.py`、`host_ui/app/server.py` 的兼容路径、`host_ui/Lite2HostUI*.spec`、`host_ui/build_desktop.ps1`、`host_ui/install_desktop.ps1`、`host_ui/web/*`；原则上保持已有 UI 和 API。

**验收：**原 EXE/桌面入口启动；地图加载、手动点目标、A* 路径和机器人状态显示完整；mock 行走/取消/急停正常；地图/录制写入用户数据目录；打包后无仓库路径依赖。此阶段真机链路保持现有控制授权/配置，不切换新控制器。

**回退：**恢复阶段 0 的 EXE、配置、spec、资源与启动快捷方式；保留旧构建目录。

### 阶段 2：建立 Mock/Remote Adapter（不接 actuator）

**目的：**GUI 不直接持有导航业务对象，通过一份窄客户端接口选择本地 Mock 或远端 API；为之后分离做可验证 seam。

**接口草案：**

```text
MissionClient
  health() -> HealthSnapshot
  snapshot() -> RobotSnapshot       # map/meta、pose、nav/path、task、安全状态
  submit(TaskCommand) -> TaskAck
  cancel(task_id, command_id) -> TaskAck
  heartbeat(operator_id, lease_id) -> HeartbeatAck
  estop(reason) -> SafetyAck        # 始终允许，远端实现不得因普通操控租约拒绝急停
```

`MockMissionClient` 包装现有 HostNode/mock transport；`RemoteMissionClient` 仅调用现有 `/api/*` 与 `/ws`，使用兼容现有 UI JSON 消息的 adapter。不可在 GUI 添加第二套 A* 或路径追踪。

**候选修改文件：**新增 `host_ui/app/clients/{base,mock,remote}.py`（或等价小模块）；修改 `host_ui/app/server.py` 仅引入 client 工厂/依赖点；核对并明确由哪个机载入口承载 `/api/*` 和 `/ws`：`lite2_sim/onboard/__main__.py` 有 `create_app`，但当前 systemd 服务执行的 `runtime_node.py` 没有 HTTP server；`host_ui/web/app.js` 如必要增加 endpoint/profile 配置；`host_ui/app/types.py` 增补必要的显式 DTO。暂不移除 HostNode API。

**验收：**同一原 GUI 页面分别连接 Mock 和测试 Remote fake server；手点 goal → command ack → nav/path snapshot → cancel 完整；断线转为只读/零命令，不暗中退回本地实际控制；EXE 冒烟和 mock 回归通过。

**回退：**切换配置回原 `create_app + HostNode` 路径；保留新增 adapter 文件但不默认启用。

### 阶段 3：独立机载任务/导航服务（ROS/硬件输入、影子输出）

**目的：**让 Xavier 导航服务有自己的运行入口、任务状态和契约，不再因 `host_ui`/GUI import 才能运行；仍然只回传候选和路径，不发运动指令。

**前置条件：**阶段 0 已确认 Python 3.6.9 兼容路线；ROS Melodic 维持不升级。现有部署资料记录 Python 3.10，而目标是 3.6.9，必须解决兼容性或经用户认可调整平台基线后才可验收。不能把 Python 注解批量改写作为未经测量的机械迁移。

**建议边界修改文件：**

- 新增最小 `lite2_sim/contracts/`（仅稳定 DTO/schema/单位/frame/time domain/version；不要做通用框架）。
- 新增 `lite2_sim/mission/` 或将 `lite2_sim/onboard/missions.py` 保留为唯一 MissionLedger，并使 Mission runtime 接收窄的 Navigation/Control interfaces。
- 修改 `lite2_sim/onboard/runtime.py`，移除 `HostNode` 继承，使用组合持有必要的导航、任务、录制组件；只抽取 Host UI 确认需要的最少通用实现，避免复制两套 Node。
- 修改 `host_ui/app/server.py` / `host_ui/onboard_terminal.py` 仅作为原 UI Remote client/服务入口，不将桌面 GUI 安装为机载算法依赖。
- 评估将已验证的导航实现集中到 `lite2_sim/navigation/` 或兼容 `navigation_core` 包路径；`host_ui/app/nav.py` 继续以兼容 facade 导入同一源码。
- 继续使用/小幅演进 `lite2_sim/onboard/transport.py` 与 `lite2_sim/hardware/onboard_ros_ingress.py`：冻结 IPC schema v1；新字段走可选字段或显式 schema 版本。
- 部署入口：`lite2_sim/onboard/runtime_node.py`、`lite2_sim/onboard/__main__.py`、`lite2_sim/hardware/run_onboard_navigation.sh`、`lite2_sim/hardware/run_onboard_ros_ingress.sh`、`lite2_sim/launch/onboard_navigation.launch`、对应 systemd unit。先决定 runtime loop 与 HTTP/WS server 是同进程挂载还是由受支持的 Remote API gateway 暴露；不得运行两个 OnboardNode 争用同一 MissionLedger。配置和 ledger 用绝对路径/明确 WorkingDirectory。

**验收：**ROS bag/replay 输入可重复得到相同 map/pose/goal/path；原 UI 经 Remote client提交任务并显示 onboard path/status，且实际 systemd 服务确实提供对应 API（不是只启动无 HTTP 的 `runtime_node` loop）；单一 OnboardNode/ledger owner 得到验证；杀掉 GUI 后机载任务状态/故障门禁仍由 onboard 维护；杀掉/断开 ingress 后候选归零、任务停止/暂停；确认没有 `/airace/cmd_vel` publisher、无厂商 UDP/SDK socket、无 arm 权限；重启将活动任务标 interrupted；服务可在 Python 3.6.9 和 ROS Melodic 实际目标镜像启动。

**回退：**停止新 systemd/launch 服务，恢复阶段 0 服务单元/部署包；UI client 配置回旧 Host 模式；新机载控制权限始终关闭，所以回退不需从新服务抢占运动控制权。

### 阶段 4：实机导航（先控制 Adapter，再单点受控）

**目的：**授权一个唯一控制路径执行点到点导航；Windows Host 旧控制链和新机载控制链不得同时拥有 SDK 权限。

**候选修改文件：**新增/修改 `lite2_sim/control_adapter/`（只含必要的本地输出 adapter、安全门与 lease）；`lite2_sim/hardware/lite2_live.py`（仅在明确的控制权协议验收后修改或增加新桥接 mode）；`lite2_sim/onboard/transport.py` 由 shadow mode 明确切到 gated actuator adapter；配置与 service unit增加 `shadow/real` 明确模式，默认 shadow；`docs/subsystems/onboard/*` 和 checklist 更新证据。

**硬门禁（全部通过且现场人员授权后才能进行首个低速点动）：**

- 单一 control owner：带 token/session generation/租约的原子 acquire/release；旧 Host 输出确认零速并释放后新 adapter 才能 acquire，反向切换顺序明确。
- 机载急停可本地触发、锁存，独立于 UI/网络；人工复位需要满足现有硬件/执行状态条件。
- ROS/IPC/操作者心跳、odom、map/TF 校正、深度与 obstacle 数据超时或无效时机载输出立即零速并撤销导航；恢复不能自动续跑旧 goal。
- 机载速度和加速度硬限幅低于设备验证上限；配置不能由 GUI 提高硬上限；execution_guard 再校验权限、姿态、basic、遥控接管、命令 freshness。
- 真机授权检查包括场地隔离、可用物理急停/遥控器、现场负责人明确授权、低速短行程、逐步扩大范围；每次产生运动的验收都由人主动开始，禁止自动下发。
- obstacle guard 实际部署、零速 SDK 回执、控制权原子交接、真机失联停车均有记录；只看到候选归零不算机器人停车确认。

**验收：**先不运动地检查唯一 publisher/owner、权限拒绝、安全故障注入；再由现场人员明确授权执行最低速度短行程，验证目标到达、取消、急停、断网/进程崩溃停车与重新人工授权；记录真实 SDK 输出与速度上限。未过任一门则保持 shadow。

**回退：**机载触发急停并确认 SDK 零速；释放新 owner；恢复原 Host 链路并人工确认旧链路状态。无法确认零速时不得切换 owner/自动重试，保持急停由现场人员处置。

### 阶段 5：探索

**目的：**复用已验收的 Navigation 和 Control Adapter，只增加 frontier/Mission 的任务行为。

**候选修改文件：**`lite2_sim/onboard/runtime.py`/新 Mission 模块；`lite2_sim/controllers/sensor_capture/navigation_core/exploration_grid.py`、`exploration_adapters.py`、`unified_frontier.py`（仅修接入与边界问题，不重写算法）；`host_ui/web/app.js` 和 status DTO 只为展示探索状态；测试新增 frontier replay fixtures。

**验收：**先只跑 map replay/mock；验证连通域、安全回退点、blacklist/重复进展/完成判据、地图更新后重选；其后用人工授权受限真机区域探索，逐次限时/限区，急停可打断，断联即停止。不得将“无候选”误判成“任务成功”。

**回退：**停止 exploration task；Navigation 单点 goal 模式保持可用；配置关闭探索即可回到阶段 4。

### 阶段 6：YOLO/Perception

**目的：**把检测作为带来源时间戳、置信度、坐标 frame 和有效期的任务证据；通过 Mission 决定是否重观测或生成目标，绝不由 YOLO 直接给速度。

**候选修改文件：**`lite2_sim/scripts/run_rescue_vision.py`、`lite2_sim/onboard/runtime.py`/任务观察接口、`lite2_sim/onboard/transport.py` detection schema、`lite2_sim/controllers/sensor_capture/navigation_core/rescue.py` 及测试/数据配置。ROS 话题 `/rescue/detections` 既有边界保持隔离。

**验收：**先离线 replay/synthetic fixture 做 false positive、时戳过期、重复 detection、坐标系错误和置信度阈值验证；再部署被动订阅观察（不运动）；最后才在阶段 4/5 安全门全部维持时，由人工批准单独任务。视觉丢失/低置信度不得保持最后一条运动指令。

**回退：**关闭 detection subscriber/task capability，任务回到无视觉导航/探索；不影响 GUI、单点导航和 mapping。

## 2. 最小测试体系

不在本审计阶段运行或新增测试。未来每阶段按改动范围添加最少测试：

### 快速单元测试（本地，无 ROS/硬件）

- 目标坐标/地图 frame 转换，A* 失败语义和安全限幅；MissionLedger command 幂等、重启恢复；SafetyCore 急停/心跳/限速/权限状态机；Mock/Remote adapter 错误和断线只读行为。
- 推荐现有基线命令（执行阶段才运行）：

```powershell
python -m pytest host_ui/tests/test_navigation.py host_ui/tests/test_node.py host_ui/tests/test_safety.py host_ui/tests/test_onboard_terminal.py
python -m pytest lite2_sim/tests/test_onboard_runtime.py lite2_sim/tests/test_onboard_transport_regressions.py
```

- 目标 Xavier 需要使用 Python 3.6.9 对应可安装 pytest 版本；上面命令是仓库当前 Windows 环境示例，不代表目标兼容。

### 通信契约测试（本地 fake ROS/socket）

- IPC JSONL schema/version、sequence 重复/倒序、时间域/过期样本、超长帧、断开后 candidate zero、task/command 幂等；Topic 名/ROS 类型/字段 JSON 示例；HTTP/WS DTO 兼容旧 GUI；vendor UDP 编解码只测字节级，不发真机网络包。
- 可用现有 `lite2_sim/tests/test_onboard_ros_ingress.py`、`host_ui/tests/test_ros_adapter.py`、`host_ui/tests/test_ssh_ros.py`、`host_ui/tests/test_vendor_protocol.py` 为基线；pytest 命令同上按需追加。

### ROS 回放集成测试（不连接 actuator）

- 受控 rosbag 或 fixture 回放 `/projected_map`、`/odom`、原始校正 TF/graph activity、`/rslidar_points`、深度、state/execution；验证时间戳、frame、map freshness、TF fail-closed、目标→路径→候选变化与旧 GUI 显示一致。
- 命令模板（bag 和 launch 参数必须由操作者选择，审计不假设存在某个 bag）：

```bash
source /opt/ros/melodic/setup.bash
roslaunch lite2_sim onboard_navigation.launch config:=/tmp/audit_config.json socket:=/tmp/airace-audit.sock
rosbag play --clock --pause /path/to/approved_replay.bag
rostopic echo /airace/onboard/status
rostopic echo /airace/onboard/path
rostopic echo /airace/onboard/candidate
```

确认 ingress/runtime 没有发布 `/airace/cmd_vel`；bag 不得重放控制话题。测试使用隔离 ROS master/网络，明确 `ROS_MASTER_URI`，候选必须仍是 shadow。

### 人工授权真机测试（仅阶段 4 起）

- 不提供无人值守自动运行命令。现场人员明确确认场地、设备姿态、物理急停、限速、单一 owner、障碍防护和回退链路之后，逐项人工触发。
- 必测：无权限拒绝、操作者 lease 过期、SSH/ROS/IPC 断开、map/TF/深度/obstacle 过期、控制进程崩溃、急停锁存与复位、低速短程目标、取消时 SDK 零速回执；任何故障不自动恢复旧目标。
- 记录审批人/日期、二进制和配置哈希、Topic graph、SDK 零速证据、速度上限、故障注入结果、回退决定。无硬件确认则标记未验收，不以 simulation/replay 代替。

## 3. 变更控制与完成标准

- 一阶段一小组文件、单独提交/备份点、阶段验收记录；不可将阶段 3–6 文件提前混入 GUI 修复。
- 不做 rebase/reset/clean 或删除工作；保留现有未提交变化。每阶段只新增/修改列明文件；若真实需要扩大清单，先更新方案并记录影响。
- 默认配置永远是 `mock` 或 `shadow`，启用 real 需本机显式配置并通过机载权限服务；不可由远端 GUI 单独切换至 real。
- 最终达标定义：旧 EXE/GUI仍可用；Xavier 在指定 Python/ROS 约束下可独立执行任务和导航；ROS 和 Mission 边界有版本化契约；探索/YOLO独立可关停；运动只经唯一机载安全控制 Adapter；急停、失联零速、限速、控制权检查和人工授权有真机证据。

