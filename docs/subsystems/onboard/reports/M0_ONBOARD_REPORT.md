# M0 — 机载服务与导航基线

- 日期：2026-11-19（Asia/Shanghai）
- 范围：`lite2_sim/` 机载运行时、ROS ingress、部署入口及本报告。
- 依据：当前 `F:\airace_clean` 工作区的源码、systemd/launch 文件及 Windows Python 3.12.4 静态与单元测试结果。
- 限制：本次未连接 Xavier、ROS master 或 Lite2；没有执行 ROS launch、systemd 状态查询、bag 回放或任何真机控制。以下部署状态只能由现场命令确认。
- 工作区保护：审计开始时 `docs/design/architecture_audit.md` 与 `docs/archive/migration_plan.md` 是未跟踪文件；本任务未修改它们及 `host_ui/`。

## 1. 当前入口与实例所有权

### systemd / ROS1 主部署路径

```text
airace-onboard-ingress.service
  -> run_onboard_ros_ingress.sh
  -> onboard_ros_ingress.py (ROS Melodic/Python 2 进程)
       ROS inputs/tasks -> Unix socket JSONL -> runtime
       candidate/status/path <- Unix socket; diagnostic ROS topics only

airace-onboard-navigation.service (Requires ingress)
  -> run_onboard_navigation.sh
  -> /usr/bin/python3 -m lite2_sim.onboard.runtime_node
       -> constructs one OnboardNode
       -> owns 20 Hz tick loop and MissionLedger
       -> binds /tmp/airace-p6-ingress.sock via ShadowRosTransport
```

`runtime_node.main()` 先对解析后的 ledger 文件创建非阻塞 `flock`，然后载入配置、构造 `OnboardNode`、调用 `connect("onboard")` 并在同一进程内循环 `node.tick()`。它每 200 ms 经 transport 发状态和路径诊断。正常退出时停止任务、关闭 node/transport 并释放文件锁。systemd unit 的 `WorkingDirectory` 是部署绝对路径，shell wrapper 将源码根加入 `PYTHONPATH`。实际部署是否与仓库中的 unit 完全一致，需现场 `systemctl cat` 核实。

### HTTP/WS 8720 入口

`lite2_sim/onboard/__main__.py` 是另一种启动方式：调用 `host_ui.app.server.create_app(...)`，用 `node_factory` 延迟创建一个 `OnboardNode`。FastAPI lifespan 中连接该 node，并由 server 自己启动 25 Hz 控制循环和状态广播；默认监听 `127.0.0.1:8720`。该入口同样会对同一 ledger 路径加非阻塞 `flock`，并由 `OnboardNode.connect()` 绑定同一 Unix socket。

仓库 systemd navigation unit **没有启动** `lite2_sim.onboard.__main__`，也没有 HTTP/WS server；它只启动 `runtime_node` loop。因此不能认为该 systemd 服务向原 GUI 提供了 8720 API。反过来，若另行启动 `__main__`，它自身会创建 node 和 tick loop，不是一个可附着到现存 `runtime_node` 的无状态网关。

### 重复实例/循环/账本评估

- 两种入口同时使用同一个 ledger 文件时，进程级 `flock` 应使第二个进程在创建 `OnboardNode` 前退出；`__main__` 在调用 `create_app` 前锁定，`runtime_node` 在构造 node 前锁定。`flock` 是进程级部署互斥，并非应用内共享实例。
- 若使用同一 socket 路径但账本路径不同，`ShadowRosTransport.start()` 连接探测后会拒绝已被占用的 Unix socket，降低双 runtime 概率。它是第二道保护，不是跨机器/跨 namespace 的统一所有权服务。
- 锁文件名是解析后 ledger 路径加 `.lock`。不同 ledger 路径可绕开账本锁；不同 socket 路径也允许第二个 Shadow transport 启动。因此配置分叉时可能形成两个 `OnboardNode`、两个导航循环和两份 MissionLedger。ROS ingress 单连接只接受一个 runtime socket client，不会把两份 mission 状态合并。
- MissionLedger 在每个 `OnboardNode` 构造时各自加载/持有；其线程锁只保护进程内数据，不能替代进程锁。重启时未完成任务被标记为 `interrupted`。ROS ingress 不拥有 MissionLedger，它仅转发 task JSON；`OnboardNode` 的 ledger 对 HTTP API 与 ROS task ingress 是同一实例内的权威账本。
- 所以当前标准 systemd 拓扑预期是 **一个 ingress + 一个 runtime/OnboardNode + 一个 ledger owner + 一个 tick loop**。代码有冲突保护，但目前没有 Xavier 进程表、socket inode、ledger lock 或运行日志证据证明目标机器实际上只有这一套。

## 2. ROS ingress、IPC 与 Shadow 输出

`lite2_sim/hardware/onboard_ros_ingress.py` 是 ROS Melodic 侧适配进程，订阅 state/execution、map、odom、TF/graph 活动、点云、深度、任务、heartbeat 和 detections；通过有界队列和 Unix domain socket 发送 JSON Lines（`lite2-onboard-ipc-v1`）给 Python 3 runtime。它发布 `/airace/onboard/candidate`、`/airace/onboard/ingress_status`、`/airace/onboard/status`、`/airace/onboard/path` 诊断信息。

`ShadowRosTransport` 是 socket server/runtime 侧。它接收 ingress 输入及 task/heartbeat 回调，并将 runtime 的候选/状态/路径送回 ingress。源码明确 `motion_output_enabled=False`，没有 SDK publisher；ingress 源码也明确没有速度命令 publisher。**这是代码路径的 Shadow 属性，不是已在现场 ROS graph 验证的事实。**本轮没有启动 ROS，不能报告现场 `/airace/cmd_vel` 发布者数量。

## 3. Python 兼容性

本机执行环境为 Windows Python 3.12.4。对 12 个关键运行文件用 Python AST 的 3.6 grammar 模式解析均通过；这只能说明这些文件的语法树未触发该语法检查，不能证明 Python 3.6.9 可导入或运行。另对 runtime 直接依赖的 Host UI 模块作了静态检查，发现明确不兼容因素：

- 多个核心模块使用 `from __future__ import annotations`，此 future feature 在 Python 3.6 不存在。
- `X | None` 等 PEP 604 联合类型注解在 Python 3.6 求值时不支持；即使相关注解有意延迟，也不能依赖 Python 3.6 不具备的 future import。
- `list[...]`、`dict[...]` 等内置泛型注解依赖较新的 Python 行为；当前模块有广泛使用。
- `host_ui.app.types`、transport base 等依赖 `dataclasses`，标准库 dataclasses 从 Python 3.7 才提供（Python 3.6.9 环境需外部回移植包，并验证依赖）。
- `runtime_node` 与 `__main__` 都导入 `host_ui.app.config`；`runtime.py` 继承 `HostNode`，并经 node/nav/types/transport/explore 等导入更多 Host UI 代码。因此 Python 3.6 兼容问题不是只改 `runtime_node.py` 即可解决。
- systemd wrapper 使用 `/usr/bin/python3`，没有固定小版本；仓库注释/方案的 Python 3.10 记录不能证明当前 Xavier 安装版本。

结论：现状不能宣称兼容 Python 3.6.9，且已有足够静态证据表明未经兼容改造将无法直接运行。尚未在真实 Xavier Python 3.6.9 执行编译、导入、依赖解析或启动验证；也没有确认现场到底安装 Python 3.6.9 还是 3.10。M2 必须先选定并现场核验平台基线，不能用本机语法检查代替。

## 4. 测试结果

在当前 Windows/Python 3.12.4 环境执行：

```text
python -m pytest lite2_sim/tests/test_onboard_runtime.py \
  lite2_sim/tests/test_onboard_transport_regressions.py \
  lite2_sim/tests/test_onboard_ros_ingress.py
66 passed in 2.64s
```

覆盖 Runtime 行为、transport 回归和 ROS ingress 的离线测试。测试没有连接 ROS master、创建 Xavier systemd 服务或调用 SDK；不能据此声称 ROS Melodic 部署、目标 Python 兼容、硬件安全或现场 topic graph 已验收。

## 5. M2 机载独立化的最小改造边界

目标应是保留一个权威机载 runtime，而不是让 HTTP 网关复制/再创建一个导航对象。

1. 将 `OnboardNode(HostNode)` 改为机载 Runtime 的组合结构，去除 `host_ui.app.*` 运行时导入；抽取经确认必要的共享导航、安全、地图和状态接口到明确的机载可部署模块，导航算法保持单一实现，不复制或重写。
2. 让一个 supervisor/进程创建唯一 MissionLedger、唯一导航状态和唯一 tick loop。HTTP/WS 如与 runtime 同进程挂载，必须把同一个实例注入 API；如独立 gateway 进程，则 gateway 仅经版本化 IPC/RPC 请求/读取 runtime，禁止实例化 `OnboardNode`、开启 tick loop 或打开 ledger。
3. 把进程唯一性提升为显式部署契约：唯一 systemd runtime unit、唯一 ledger 的绝对路径、唯一 IPC endpoint；HTTP gateway 不持有 ledger 锁。保留 ledger/runtime 的单实例锁和 socket 单连接检查作为 fail-closed 防护，并明确重复启动时的告警/状态检查。
4. 固定 IPC schema、字段单位/frame/时间域、重连及断开后的候选归零行为；ingress 继续作为 ROS1 进程，避免把 ROS Melodic Python 依赖导入 Python 3 runtime。
5. 单列 Python 基线工作：若必须使用 3.6.9，需要逐个解决 runtime 依赖闭包中的语法、注解、dataclasses 和第三方包版本，并在目标镜像执行 compile/import/launch。不能仅因 Ubuntu 18.04 或 ROS Melodic 推断 Python 版本。
6. M2 验收先在 mock/replay/shadow：启动 runtime 和 gateway 后只观察到一个 runtime PID、一个 ledger owner、一个 socket server 和一个 tick loop；HTTP/WS 提交任务与 ROS ingress 任务进入同一个 ledger；停止 GUI/gateway 后 runtime 仍在；停止 runtime 后 ingress 候选归零；确认没有 `/airace/cmd_vel` publisher、SDK socket 或 arm 权限。真机控制授权不属于 M0/M2。

## 6. Xavier 现场检查与 Shadow 启动命令

以下命令用于现场核实仓库所述部署。启动前应由操作者确认 ROS master、配置、绝对 ledger 路径和回放输入；这些命令不会发送运动命令，但应确认候选 topic 没有被任何执行链订阅。不要启动 `lite2_sim.onboard.__main__` 与 systemd runtime 并行。

### 环境、服务和进程状态

```bash
python3 --version
/usr/bin/python3 --version
source /opt/ros/melodic/setup.bash
echo "$ROS_MASTER_URI"
systemctl cat airace-onboard-ingress.service airace-onboard-navigation.service
systemctl status airace-onboard-ingress.service airace-onboard-navigation.service --no-pager
systemctl show airace-onboard-ingress.service airace-onboard-navigation.service -p MainPID -p ActiveState -p SubState
journalctl -u airace-onboard-ingress.service -u airace-onboard-navigation.service -n 200 --no-pager
pgrep -af 'onboard_ros_ingress|lite2_sim.onboard.runtime_node|lite2_sim.onboard'
ss -xlpn | grep airace-p6-ingress || true
```

同时检查 ledger 与锁文件路径、文件 owner/权限，并确认只有一个 runtime PID。`systemctl status` 和进程列表结果须保存为现场证据；仓库静态文件不能替代这些输出。

### ROS graph 与 Shadow 属性

```bash
rosnode list
rostopic info /airace/onboard/candidate
rostopic info /airace/onboard/status
rostopic info /airace/onboard/path
rostopic info /airace/cmd_vel
rostopic echo -n 1 /airace/onboard/ingress_status
rostopic echo -n 1 /airace/onboard/candidate
```

预期由 ingress 发布 onboard 诊断 topics；`/airace/cmd_vel` 应没有来自新 onboard shadow runtime 的 publisher。必须检查实际订阅者是否存在候选到执行器的桥接；只检查 publisher 不足以证明候选永远无法驱动执行器。

### Shadow/Replay 启动

首选按现场批准的 systemd unit 启动，并核实 unit 使用 shadow-only 部署包：

```bash
sudo systemctl start airace-onboard-ingress.service
sudo systemctl start airace-onboard-navigation.service
```

若在隔离 ROS master 上手动回放，使用已确认的绝对路径及独立 socket/ledger，避免与 systemd 实例冲突：

```bash
source /opt/ros/melodic/setup.bash
export ROS_MASTER_URI=http://127.0.0.1:11311
roslaunch lite2_sim onboard_navigation.launch \
  config:=/ABS/PATH/host_ui/config.json \
  ledger:=/tmp/airace-m0-replay-tasks.json \
  socket:=/tmp/airace-m0-replay.sock rate:=20.0
```

另一个终端按批准的输入执行 `rosbag play --clock --pause /ABS/PATH/APPROVED.bag`，再观察 status/path/candidate。禁止重放控制话题；此仓库 launch 只启动 navigation runtime，ROS ingress 需另行按其 wrapper 启动并将同一个 socket 参数传给两端。仓库 launch 中默认 socket 与 ingress wrapper 默认 socket 相同，但 replay 时应同时显式覆盖两端。

### 明确待现场验证

- Xavier OS、Python 小版本、依赖版本与源码导入闭包；当前没有 Python 3.6.9 实机证据。
- 两个 systemd unit 实际内容、启用状态、MainPID、日志和重启历史；当前没有连接目标机。
- ROS master 可达性、实时 node/topic/service graph、真实 map/odom/TF/depth/cloud freshness。
- ingress/runtime 的 IPC 连接、候选失联归零、任务 ack/ledger 同实例，以及进程重启后的 interrupted 行为。
- `/airace/cmd_vel` publisher/subscriber 及任何候选转执行器桥；新 Shadow path 未现场验证。
- 实际配置/ledger 绝对路径、磁盘权限、唯一 ledger/socket owner。

## 7. M0 结论

当前代码提供两套互斥但各自创建 `OnboardNode` 的启动模式。systemd 模式是 ROS ingress + 独立 `runtime_node`，并不提供 8720；`__main__` 是带 HTTP/WS 和自身导航循环的单进程入口。文件锁与 socket 绑定有助于阻止同路径重复实例，但配置路径分叉及目标机服务状态未核实，不能把互斥机制当作运行时拓扑证明。Runtime/Transport/IPC 的 66 项本机离线测试通过；Python 3.6.9 兼容性明确未成立，Xavier 部署与 ROS graph 均待现场验证。M2 应先确立唯一 runtime/账本所有者，再让网关共享实例或仅作无状态远程代理。
