# 内聚/耦合治理路线图（长期目标）

- 制定日期：2026-11-22
- 状态：长期目标。分阶段执行，任何阶段都不得改变现有安全门禁与证据口径。
- 关联文档：[架构审计（2026-11-19 现状）](architecture_audit.md) · [工程约定](../../CLAUDE.md) · [验收状态矩阵](../audit/验收状态矩阵_20261118.md)
- 本文回答两件事：**现在哪里违反高内聚低耦合**、**按什么顺序、用什么验收标准长期治理**。

## 0. 判定口径

“高内聚低耦合”在本项目里不按文件数量或目录美观度判定，而按以下六条可检查的标准：

| # | 标准 | 检查方式 |
|---|---|---|
| 1 | 一个模块只服务一个领域；跨领域职责必须拆出协作者 | 人工评审 + 模块方法清单 |
| 2 | 依赖方向单向：`navigation_core` ← 领域/运行时 ← 接口/入口；底层不得反向 import | AST 导入图 |
| 3 | 同一能力只有一个生产实现；保留的旧实现必须显式标为兼容层并注明退役条件 | 重复实现清单 |
| 4 | 导入路径不依赖仓库布局或 `sys.path` 注入（入口除外） | `sys.path` 扫描 |
| 5 | 打包产物可独立导入并通过冒烟测试；清单自动生成 | 构建 + import 测试 |
| 6 | 配置默认值单一来源；运行时开关语义可解释 | 配置清单比对 |

## 1. 全项目筛查结果

规模为实测（排除 `airace-nav2-rosbags/`、`.venv*`、`dist/` 与 `ros1_ws` 中的第三方源码）。

| 区域 | 规模 | 实际职责 | 判定 | 处置 |
|---|---|---|---|---|
| `host_ui/app` | 25 py / 11.9k 行 | HTTP/WS 仅 `server.py`（约 1.2k 行）；其余是导航、探索、安全、地图、录制、传输 | **名实不符**：UI 包承担领域层 | 拆协作者，`server` 依赖协议而非具体类 |
| `host_ui/web` | 6 文件 / 约 240 KB | 唯一前端（`app.js` 135 KB） | 单体前端，但审计明确禁止重写 | 接受现状，不新增第二个前端 |
| `host_ui/tools` | 11 py / 1.9k 行 | 验收、诊断、回放验证 | 与 `lite2_sim/tools` 边界不清 | 制定放置规则 |
| `navigation_core` | 28 py / 5.6k 行 | 25 个模块，仅 9 个在产品路径；其余为工具/基准/测试使用 | **入口过宽**：`__init__` 急切导入全部 | 包内分组；`__init__` 只导出契约 |
| `lite2_sim/onboard` | 10 py / 2.7k 行 | 机载运行时、任务账本、IPC 传输 | **继承 UI 的上帝对象** | 组合替代继承 |
| `lite2_sim/hardware` | 24 py / 5.4k 行 | ROS 节点、厂商桥、安全 guard、离线诊断四类混放 | 低内聚 | 子目录拆分 |
| `lite2_sim/nav2` | 已下线（2026-11-25 删除 11 文件） | ROS2 影子轨道：第三套前沿探索 + 速度中继 | 已移除 | 文档归档 `F:\airace_archive\20261125_nav2_removed\` |
| `lite2_sim/tools` | 11 py / 1.1k 行 | 打包导出、视觉训练、回放、环境收集 | 用途混杂 | 按用途拆分 |
| `lite2_sim/config` + `launch` | 5 + 2 文件 | 配置与启动 | 配置来源多 | 收敛默认值来源 |
| `navigation_benchmark` | 35 py / 4.3k 行 | 33 个平铺脚本 + 结果目录 | 裸 import（8 处）、产物入库 | 包化导入；结果外置 |
| `scripts/` | 3 py | 环境检查、离线测试、候选验收 | 清晰 | 保持 |
| `onboard_lite/` | 3 py | 兼容 shim + 模块级脚本 | 已退役 | 2026-11-23 移出工作区（外部归档） |
| `lite2_console/` | 5 文件 | 已被 `run_web_console.sh` 宣布退役 | 已退役 | 2026-11-23 移出工作区（外部归档） |
| `research/` | 143 个受控文件，**0 个 .py** | 数据、权重、文档、launch | 与代码隔离良好 | 保持，不引入代码 |
| `deploy/lite2_autostart` | 10 文件 | systemd + shell | 清晰，但与源码路径强耦合 | 保持，路径变更需同步 |
| `ros1_ws/src/vendor` | 3174 个受控文件 / 87 py + C++ | 厂商 ROS 树；`octomap_server` 有 **+95/−2 行本地补丁** | **未登记的分叉** | 补丁化、参数外置、记录版本 |
| `docs/acceptance/evidence` | 100 个受控文件 | 验收证据（路径契约，代码会读） | 曾复制整包源码（65 py，正在删除） | 只留 JSON/manifest/hash |
| 根目录 | `.tmp_remote_diag2.py`、`airace-nav2-rosbags/` | 草稿脚本、第三方 PyInstaller 包 | 未跟踪，混在工作区 | 归档或加入忽略 |

## 2. 跨区耦合实测

### 2.1 依赖方向（AST 全量扫描，289 个模块）

- `navigation_core` **出边为 0**——唯一的干净底层，必须保持。
- 主流向：`navigation_core` ← `host_ui.app`（8 条）← `lite2_sim.onboard`（10 条）。
- 入度最高：`host_ui.app.types` 51、`host_ui.app.config` 37、`navigation_core.contracts` 30、`host_ui.app.nav` 21、`server` 20、`node` 17。
- 无导入环。
- `HostNode`：2,102 行 / 77 个方法 / 17 个直接依赖者；`server.py` 40+ 条路由直接面向它。

### 2.2 重复实现清单（同一能力多份实现）

| 能力 | 份数 | 位置 | 风险 |
|---|---:|---|---|
| 前沿探索 | 2 | `host_ui/app/explore.py`；`navigation_core/unified_frontier.py`（+`sim_frontier_port`） | 阈值/失败记忆语义漂移 |
| A* 规划 | 2 | `host_ui/app/nav.py`；`navigation_core/planner.py` | 两套 `PlanResult` 同名不同义 |
| 位姿合成 | 3 | `ssh_ros_stream.py`；`onboard_ros_ingress.py`；`ros1.py` 回退 | 完整性规则不一致 |
| 厂商协议 | 2 | `host_ui/app/protocol.py`；`lite2_sim/hardware/vendor_protocol.py` | 逐字节手工同步 |
| 角度归一 | 3 | `types.wrap_deg`；`grid.wrap_angle`；`pure_pursuit.wrap_angle` | 包内重复 |
| 前沿默认参数 | 3 套 | `config.py::DEFAULTS.explore`；`explore.py::_DEFAULT_CFG`；`unified_frontier.DEFAULTS` | 默认值与校验范围不一致 |
| 配置来源 | 5+ | `config.json`、`config.example.json`、`perception.json`、`unified_frontier_v1.json`、`shadow_params.yaml`、launch 参数、环境变量 | 无法回答“实际生效值” |

**2026-11-23 处置记录（交付前清理）**：逐项核实后，前沿探索、A*、位姿合成、厂商协议四组都不是死代码——它们分别跑在共享核心 / host 回退 / Nav2 实验轨道 / 机载与上位机两个发布物里，直接合并会改变行为。因此本次只做两件事：① 在 `lite2_sim/tests/test_architecture_boundaries.py` 增加 `DUPLICATE_IMPLEMENTATIONS` 登记表与守卫测试（文件必须存在、必须写退役条件）；② 合并仍按 Phase 3 执行，前置条件是 shadow 对照证据。真正的死代码与生成物已按本表“处置”列清理，明细见 `F:\airace_archive\20261123_cleanup\`。

### 2.3 导入与路径

- 30 个文件 / 36 处 `sys.path.insert`；其中 `nav.py` 在库模块导入时修改全局解释器状态。
- `lite2_sim/` 与 `lite2_sim/hardware/` 无 `__init__.py`；同一文件存在包名与裸名两种导入身份（`execution_guard`、`vendor_protocol`、`obstacle_guard`）。
- `lite2_sim/nav2` 已于 2026-11-25 移出工作区；`lite2_console` 与 `onboard_lite` 已于 2026-11-23 移出工作区。

### 2.4 打包与产物

- `build_lite2_deployment.py` 的手写清单缺 5 个 `navigation_core` 模块，**已复现** `ModuleNotFoundError: navigation_core.depth`。
- 同一份清单在 `build_onboard_shadow_bundle.py` 中重复维护。
- 机载影子包必须整包携带 `host_ui/app` 与 `host_ui/web`（继承依赖导致）。
- 厂商 C++ 补丁（`octomap_server`：传感器原点、室内地面分割、地图 origin 旋转）为工作区未提交改动，且包含 `-0.371`、`0.10`、`0.03` 等魔法数；这些直接影响地图生成，应参数化并纳入版本记录。

## 3. 目标边界

```
入口/接口        host_ui/app/server.py · host_ui/run.py · lite2_sim/onboard/__main__.py
                 lite2_sim/hardware/*_node.py · deploy/
                        │ 只依赖协议/契约
领域/运行时      host_ui/app/{node,nav,explore,state,mapstore,recorder,...}
                 lite2_sim/onboard/{runtime,missions,transport,recorder}
                        │ 单向
契约/算法        navigation_core/{contracts,grid,planner,pure_pursuit,...}
                 host_ui/app/types.py
                        │
基础设施         mapstore · transports · recorder · 日志
```

允许：上层 import 下层；同一层内只经显式接口协作。
禁止：`navigation_core` import 任何上层；产品代码 import `tests/`、`tools/`、`navigation_benchmark/`；库模块修改 `sys.path`；新增并行实现而不在本文登记。

## 4. 分阶段路线图

### Phase 0 — 修复正确性（约 1 周，零行为变化）

交付：
1. 打包清单改为 AST 导入闭包自动生成。闭包从 `navigation_core/__init__.py` **加随包发布的入口文件**（`tools/replay_navigation.py`、`tests/test_navigation_core.py`、`hardware/lite2_live.py` 等）播种，并**跟随惰性导入**；当前得到 23 个模块，覆盖 `control/session/course/terrain/evaluation/exploration_adapters/controller_adapter`。只做 eager 闭包会反向丢掉这些模块——这是首轮实现被审查抓到的回归，已修复。
2. 机载 Shadow 包改为按目录收集 `lite2_sim/onboard`、`host_ui/app`、`host_ui/web`，并加入 `lite2_sim/__init__.py`、`lite2_sim/hardware/__init__.py`；新增模块（`nav2_suggestion.py`、`local_cost.py`）不再需要改手写清单。
3. 补 `__init__.py`，统一绝对导入；脚本入口保留单一引导。
4. `onboard_lite/nav_stack.py` 改为 `main()`；`lite2_console/` 归档（文档标注退役，未删文件）；根目录草稿清理另行执行。
5. 证据目录只保留 JSON/manifest/hash，不再复制源码（由当前重构批次完成）。
6. 新增架构边界测试（纯 AST）：规则 1 核心不得反向导入；规则 2 产品不得导入 tests/tools/scripts/benchmark；规则 3 非入口库模块不得在 import 时改 `sys.path`（含别名、`extend`、切片赋值，ratchet 白名单按“文件+操作”而非行号）；规则 4 `navigation_core/__init__.py` 的包内导入目标必须存在；规则 5 禁止长路径 `lite2_sim.controllers.sensor_capture.navigation_core`。
7. 新增 `test_bundle_closure.py`、`test_shadow_bundle.py`：解包后在隔离解释器导入 7 个核心模块、运行随包 `replay_navigation.py --help`、断言 Shadow 包包含全部 onboard 模块与包标记。

执行证据（2026-11-22，OFFLINE-ONLY）：Phase 0 目标测试全绿（闭包/边界/shadow/门面契约/pose_gate）；`lite2_sim/tests` **357 passed / 8 skipped**；`host_ui/tests` **826 passed / 1 skipped**；ruff 全绿。部署包解包后 `import navigation_core.control/session/course/terrain/evaluation/exploration_adapters/controller_adapter` 全部成功，`replay_navigation.py --help` 退出码 0；归档的 navigation_core 文件集与动态闭包**逐项相等**（不是仅包含子集）。

第二轮对抗审查后的补充修复：
- rescue overlay 补 `hardware/perception_config.py` 与 `config/perception.json`（否则 `lite2_sim.onboard.transport` 在旧 checkout 上导入失败）；
- 部署包 manifest 增加 `unpack_into: <deploy_root>/lite2_sim/` 并随包写 `DEPLOY_LAYOUT.txt`（服务单元按该路径寻址）；
- hardware 打包测试改为**传递闭包**：任一已发布 hardware 模块的本地导入缺失即失败，防止退回手写清单；
- 边界测试补齐 `sys.path` 赋值/切片/`__setitem__`/别名、动态 `import_module`、全仓（含入口目录）长路径检查；
- shadow 测试补齐 host_ui/app 全量文件与 onboard 绝对导入解析。

第三轮（e0 只读复核）后的收口：
- 闭包种子不再手写：构建器从 `EXTRA_FILES` 中自动挑选“引用了 navigation_core 的 .py”作为种子；测试增加“归档内任一入口文件的 core 依赖必须在包内”的独立守卫；
- 动态导入守卫：随包文件若用 `import_module`/`__import__` 字面量引用 navigation_core 即失败，要求显式声明；
- shadow 测试改为扫描**所有已暂存 .py**（onboard、host_ui/app、hardware）的导入并在包内解析，修正相对导入的 level 计算与 `from . import x`；
- 清除 shadow 构建器 `perception_config.py` 的重复条目。

最终回归（2026-11-22，单点执行 `python scripts/test_offline.py`）：host_ui 826 passed、lite2_sim 360 passed、performance 1 passed、前端 .cjs 全过、覆盖率 **75%**（阈值 60）、ruff 通过。全员约定：全量 `test_offline.py` 只由结构治理验收方执行，避免并发写坏 `.coverage`。

退出标准：CI 绿；bundle 可导入；`sys.path` 注入不再出现在库模块中（存量仅 `host_ui/app/nav.py`，Phase 1 移除）。

### Phase 1 硬约束：锁序不变式（2026-11-22 死锁复盘）

- `stop_all` 只允许在 `_lock` 与 `_posture_lock` 之外调用；它是停车编排器，不是临界区内操作。
- `set_mapping` 保持“锁内忙检查 → 锁外 `stop_all` → 锁内双检提交”，不得把 `stop_all` 包回 `_lock`。
- 在 posture 的 `stop_all` 移出 `_posture_lock` 之前，`snapshot` 只能继续在 tick 之外调用；禁止把 snapshot 组合进 tick，否则形成 `_mission_lock → _posture_lock → _mission_lock`。
- 协作者之间只允许经上层接口单向调用；禁止互相持有具体类。

### Phase 1 — 边界收口（约 2–4 周）

交付：
1. 门面契约测试（已落地）：`host_ui/tests/test_node_facade_contract.py` 固定 40 个公共方法、15 个关键签名、7 个测试直接读取的私有字段，以及 server 依赖的 15 个 Onboard 转发方法；拆分每一步都必须保持全绿。
2. `HostNode` 门面化：操作员、安全、姿态、建图、录制、遥测、探索状态机拆为协作者，公共方法名不变。
3. `server.py` 依赖 `NodeLike` 协议；`OnboardNode` 由继承改为组合。
4. 探索实现二选一：用 shadow 对比定版，另一份降为测试夹具；两个开关收敛为一个枚举，并在 status 中报告实际实现名。
5. 位姿完整性门禁接入（`pose_gate`，先 shadow）。

退出标准：`lite2_sim.onboard` 不 import `host_ui.app.node`/`server`；机载包不再需要 `host_ui/web`；门面契约测试与边界测试全绿。

执行记录：
- **Step 1 完成（2026-11-22）**：姿态状态机、取消事件与工作线程抽到 `host_ui/app/posture_control.py`；`HostNode` 保留 `posture/_run_posture/cancel_posture` 门面与 `posture_state/_posture_cancel/_posture_thread/_posture_lock` property，`OnboardNode` 的覆盖路径未改。全量回归绿（host_ui 826 / lite2_sim 360 / 覆盖率 75%）。
- **Step 2 完成（2026-11-22）**：租约与心跳抽到 `host_ui/app/operator_lease.py`；`operator_id/operator_since/last_operator_activity` 在 HostNode 上保持可读写属性，`clients` 留在 HostNode，`release()` 的 `stop_all` 在 `_lock` 外调用。`runtime.py`/`server.py` 的读写点零改动；`object.__new__` 构造的测试通过惰性创建协作者兼容。全量回归绿。
- **Step 3 完成（2026-11-22）**：地图、预编码缓存与建图线程抽到 `host_ui/app/mapping_control.py`；`map/map_revision/_map_session/_map_payload_cache/_map_message_json/_map_cache_revision/_mapping_thread/_mapping_request/_saved_map` 保留为 HostNode 可读写属性；`set_mapping` 的“锁内忙检查 → 锁外 `stop_all` → 锁内双检提交”不变。路径解析新增 `paths.resolve_path`，node 的 `_resolve_path` 改为委托。全量回归绿（host_ui 826 / lite2_sim 370 / 覆盖率 75%）。
- **Step 4a 完成（2026-11-22）**：`SafetyGate`（`arm/disarm/engage_estop/reset_estop` + 急停恢复锁/取消事件）抽到 `host_ui/app/safety_gate.py`；HostNode 保留同名方法与 `_estop_recovery_*` 属性；`stop_all` 继续留在 HostNode 作为停车编排器，只在锁外调用。安全/姿态/nav2 定向 225 passed；单点 canonical：host_ui 826 / lite2_sim 371 / 覆盖率 75% / 退出 0。`set_teleop/set_limits` 留待 Step 4b（与探索/导航状态机耦合更深）。
- **Step 4b 完成（2026-11-22）**：`set_teleop` 抽入 SafetyGate；`set_limits/_refresh_motion_config/_apply_execution_limits` 暂留 HostNode（配置层，等 Tick/Snapshot 阶段再定）。Onboard 的 `super().set_teleop` 调用点未动。单点 canonical：host_ui 826 / lite2_sim 372 / 覆盖率 75% / 退出 0。
- **Step 5a 完成（2026-11-22）**：`start_recording/stop_recording` 与 metadata 组装抽到 `host_ui/app/recording_control.py`；`recorder` 对象仍归 HostNode（Onboard 的 `AsyncRecorder` 替换不变），`_last_recorded_nav_path_version` 保留为可读写属性。单点 canonical：host_ui 826 / lite2_sim 372 / 覆盖率 75% / 退出 0（首次运行出现一次 `test_mock_watchdog_stops_when_commands_stop` 偶发失败，单独 5/5 通过、重跑 canonical 绿）。
- **Step 5b 完成（2026-11-22）**：`TickRecordContext` 与 `record_tick/record_navigation` 抽入 `recording_control.py`；`HostNode.tick` 内两处调用保持原签名，改为薄包装构造 context；nav2 建议只消费 tick 已算好的 `navigation_suggestion`，不回读 `nav2_source`；`lite2-navigation-tick-v1` 字段未删；`_last_row_time` 保留为可读写属性。单点 canonical：host_ui 826 / lite2_sim 372 / 覆盖率 75% / 退出 0。
- **Step 6 完成（2026-11-22）**：`snapshot` / `hello` 抽到 `host_ui/app/telemetry.py`；签名与返回键集合保持不变（门面契约测试新增 29 个键的守卫），只沿用原 `_lock`/`_posture_lock` 短临界区，未新增锁；`runtime.readiness`、`first_motion`/`nav2` 字段生成位置未动，Telemetry 只读已算好的值。`_on_frame/_on_scan/clear_trail` 属状态输入，仍留 HostNode。单点 canonical：host_ui 827 / lite2_sim 372 / 覆盖率 75% / 退出 0。
- **Step 7a 完成（2026-11-22）**：探索状态字典、`_set_exploration` 与 `exploration_snapshot` 抽到 `host_ui/app/exploration_control.py`；`exploration_state` 保持同键、锁外可写，HostNode 保留可读写 property 与同名门面方法；`_exploration_tick` 签名与 tick 调用顺序未动。单点 canonical：host_ui 827 / lite2_sim 372 / 覆盖率 75% / 退出 0。
- **Step 7b-1 完成（2026-11-22）**：`start_exploration/stop_exploration/_emit_exploration_error/_refresh_exploration_preview` 迁入 `exploration_control.py`；Host 保留同名薄委托，Onboard 覆盖点的 `super()` 链不变；`_exploration_tick` 签名与 tick 调用顺序未动。单点 canonical：host_ui 827 / lite2_sim 372 / 覆盖率 75% / 退出 0。
- **Step 7b-2 完成（2026-11-25）**：`_exploration_tick/_shared_frontier_tick/_maybe_start_escape/_tick_start_escape` 等约 470 行方法体迁入 `host_ui/app/exploration_control.py`（172→666 行），HostNode 保留同名薄适配器与 5 个 Onboard 覆盖点门面分派；node.py 1629→1196 行（非空 1475→1052）。事件码/故障码/snapshot 键集合未动，锁与 `stop_all` 顺序未动。单点 canonical：host_ui **842 passed / 1 skipped**、lite2_sim **446 passed / 9 skipped**、performance 1 passed、前端 .cjs 全过、ruff 全绿、覆盖率 **76%**、退出 0。**Phase 1 至此完成**（探索实现二选一与位姿门禁接入仍按原计划另行推进）。
- 已知下手点（Step 6 快照一致性）：`MappingControl.save_map` 在 `_lock` 内做整图 `GridMap.from_payload(self.grid.to_payload())` 复制，大地图会占用 25 Hz 控制环；届时把导出移到锁外或基于不可变快照。

### Phase 2 — 包内重组（约 1–2 月）

交付：
1. `navigation_core` 内部按 `runtime/ exploration/ perception/ competition/` 分组，顶层 re-export 保兼容；`__init__` 只导出契约。
2. `lite2_sim/hardware` 拆 `bridge/ guards/ nodes/ diagnostics/`（同步 CMake、launch、部署脚本）。
3. `navigation_benchmark` 改为包内绝对导入，按 `mujoco/ real_bag/ acceptance/` 分子包，结果目录外置。
4. `ssh_ros_stream.py` 迁至机载侧（或独立 `remote_agent/`），同步两处资源路径。

退出标准：打包清单无手写文件列表；`navigation_benchmark` 可 `-m` 运行；无裸模块 import。

### Phase 3 — 归位与决策（持续）

1. **导航栈决策（2026-11-25 已定）**：Nav2 影子轨道按用户决定下线（`lite2_sim/nav2/`、`nav2_motion`、运行时 nav2 分支与测试已删除，文档归档于 `F:\airace_archive\20261125_nav2_removed\`）。当前并存两条轨道：`custom`（自研规划，默认）与 `teb`（ROS1 move_base+TEB，迁移目标）；建议通道客户端统一为 `lite2_sim/onboard/planner_suggestion.py`。
2. 配置 schema 化：按子系统给出类型与范围，未知键可见；前沿参数单一来源。
3. `lite2_sim/tools` 按“打包/视觉/回放/环境”拆分；视觉训练工具与研究材料归位。
4. 厂商 C++ 补丁：生成 patch 文件、记录上游版本、魔法数移到 launch/param。

退出标准：每个能力单一生产实现；配置默认值唯一；vendor 补丁可复现。

### Phase 4 — 长期守护（持续）

1. 架构边界测试进 CI（见下）。
2. 模块 owner 表与 ADR（架构决策记录）：新增并行实现、改变依赖方向、移动受契约约束的目录，都必须有 ADR。
3. 每季度按本文第 7 节复评一次，更新筛查表与退出标准。

## 5. 守护机制

建议新增 `lite2_sim/tests/test_architecture_boundaries.py`（纯 AST，零运行依赖）：

- `navigation_core` 不得 import `host_ui`、`lite2_sim.onboard`、`lite2_sim.hardware`、`navigation_benchmark`。
- 产品包（`host_ui/app`、`lite2_sim/onboard`、`lite2_sim/hardware`、`navigation_core`）不得 import `tests`、`tools`、`navigation_benchmark`。
- 库模块不得调用 `sys.path.insert`（白名单：入口脚本、`conftest.py`、测试）。
- 打包清单必须覆盖 `navigation_core/__init__.py` 的导入闭包。
- 重复实现清单中的每一条必须要么消失，要么带 `# compatibility-layer:` 标记与退役条件。

CI 门禁：`ruff` + 离线测试 + 边界测试 + bundle 导入冒烟。现有覆盖率阈值（60%）保持不变。

### 测试口径（2026-11-22 补充）

测试必须在**驱动路径**上制造触发条件：通过公开入口 + `tick` 推进使内部状态自然成立。禁止在断言前直接伪造被测组件的内部状态（私有时间戳、计数器、标志）或手工调用被测机制自身（如 `connect()`、`take_*()`）来“代替生产代码完成那一步”；这类用例只证明“机制存在”，不证明“机制会运行”。

例外：被测对象本身就是该状态机、且用例名/注释明确说明时，可以直接构造内部状态（例如纯状态机单元测试）。评审时把“该用例是否经过驱动路径？”列为检查项。

时间相关机制（心跳、超时、看门狗、静默判定）应支持**注入时钟**（默认 `time.monotonic`）。测试用假时钟驱动机制，既走真实判定路径，又不依赖墙钟或 `sleep`；禁止直接写机制内部时间戳来制造触发条件。

## 6. 明确不做

- 不重写 GUI（审计既有结论）。
- 不移动 `lite2_sim/`、`host_ui/`、`navigation_core/`、`navigation_benchmark/`、`scripts/`、`docs/` 的位置（路径契约）。
- 不升级 OS/ROS，不改包名/话题/TF/launch 引用。
- 不在实机验收窗口内做跨包搬迁；运动相关改动一律 shadow 先行。
- 不把 `F:\airace` 旧工作区纳入任何迁移。

## 7. 复评方法

1. AST 导入图：统计每个包的出边/入边、循环、跨层边；与本文第 2 节对比。
2. 重复实现：按能力表逐项 `grep` 符号名与入口调用点。
3. `sys.path` 注入点计数。
4. 打包闭包：构建后解包并实际 import。
5. 配置默认值：列出所有定义处，比对同名键的默认值与范围。
6. 记录差异与阶段完成度，更新本文件与 [文档索引](../README.md)。

## 附录 A：证据等级

| 结论 | 等级 |
|---|---|
| 部署包导入失败 | VERIFIED（已复现） |
| 导入图、重复实现、`sys.path`、文件规模 | OFFLINE-ONLY（Windows 静态扫描） |
| vendor C++ 补丁内容 | OFFLINE-ONLY（git diff，未在目标机重编译验证） |
| `lite2_sim/nav2` 运行行为 | UNVERIFIED（未入 git，未运行） |
| 现场阈值与运动相关结论 | NEEDS-HW |