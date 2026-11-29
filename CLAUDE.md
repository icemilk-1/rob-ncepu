# 工程约定（CLAUDE.md）

Lite2 机器狗搜救导航工程。本仓库是 **ROS1/机载工作区**；官方 MuJoCo 仿真在 `F:/airace_projects/simulation`。

## 路径契约（改目录前必读）

以下目录必须保持为**工作区根的直接子目录**，否则代码里的 `parents[2]` / `parents[1]` 锚点会失效：

| 目录 | 原因 |
| --- | --- |
| `lite2_sim/` | ROS1 包；被 `scripts/setup_catkin_ws.sh` 链接进 catkin `src/` |
| `host_ui/` | `host_ui/app/paths.py:13` 的根锚点；launch 默认 `$(find lite2_sim)/../host_ui/config.json` |
| `research/` | 被 `check_environment.py`、bundle 构建器和测试直接引用 |
| `navigation_benchmark/` | 按 `acceptance/`、`p5_real_bag/`、`p6_onboard/` 分 3 个脚本子包（原 `scan_mujoco/` 已于 `2745bd2` 整体移除，不要再引用），另有 `results/` 存冻结验收账本；脚本用 `parents[2]` 定位根 |
| `ros1_ws/src/` | 真机 ROS1 支撑包（`cmu_lite2_bridge/`、`vendor/Lite3_SLAM/`、`vendor/cmu_exploration/`）；经 `scripts/setup_catkin_ws.sh` 符号链接进 catkin，Xavier 上必须保持工作区根直接子目录；归类背景见 [workspace_taxonomy](docs/design/workspace_taxonomy_20261129.md) |
| `scripts/` | `check_environment.py` 用 `parents[1]` 定位根 |
| `docs/` | `docs/acceptance/` 是代码读取的证据路径，**不要改名** |

`tmp/`（根 `.gitignore` 已屏蔽）与 `dist/`（若存在，部署产物，不入 git）**不属于以上路径契约**，
是临时/构建产物目录，不参与工作区归类；四类速查见 [docs/design/workspace_taxonomy_20261129.md](docs/design/workspace_taxonomy_20261129.md)。

其他固定路径：
- `lite2_sim/controllers/sensor_capture` 必须在 `sys.path` 上（`navigation_core` 是顶层包）。
- `lite2_sim/ros1_dynamic_mapping` 必须留在 `lite2_sim/` 内（CMake 引用 `../hardware`）。
- `lite2_sim/tools/` 根层保留随部署包发布的 `replay_navigation.py`、`collect_lite2_environment.py`、`run_tests.py`；打包构建器在 `lite2_sim/tools/packaging/`，离线视觉训练/评估在 `lite2_sim/tools/vision/`。
- `host_ui/packaging/` 存放 Windows 桌面版打包脚本（`build_desktop.ps1`、`install_desktop.ps1`、`Lite2HostUI.spec`、`TerminalWindow.cs`）。
- `host_ui/config.json` 是 launch 默认配置，含 `token` 字段；不要移动或复制到文档/归档。
- 部署根必须包含 `lite2_sim/hardware`、`deploy/lite2_autostart`、`host_ui/config.json`。
- `host_ui/web` 是 HTTP 静态根（`server.py` 的 `WEB_DIR`），不要移动。

## 导航轨道现状（2026-11-25 起，2026-11-29 补 CMU 备选轨）

- **Nav2 影子轨道已下线**：`lite2_sim/nav2/` 与 `nav2_motion` 已删除；不要再新建或恢复 Nav2 相关代码。
- TEB 导航的机载 execute 模式使用 ROS1 `move_base` + TEB。自研局部规划用于离线和 shadow 评估。
- 机载规划建议通道统一为 `lite2_sim/onboard/planner_suggestion.py`；TEB 适配位于 `lite2_sim/hardware/teb_cmd_vel_adapter.py`，ROS1 TEB 配置位于 `lite2_sim/hardware/teb/`。
- **CMU 备选轨（工作树，未提交未部署）**：`ros1_ws/src/vendor/Lite3_Navigation/` 与 `m-explore/` 已被
  `cmu_exploration/`（CMU `local_planner`/`terrain_analysis`/`terrain_analysis_ext`）+ `ros1_ws/src/cmu_lite2_bridge/`
  取代，**不要恢复 Lite3_Navigation 路径**；TEB 配置只在 `lite2_sim/hardware/teb/`。启用靠
  `LITE2_PLANNER_BACKEND=cmu` / `LITE2_MAPPING_BACKEND=cmu`（默认 `teb`/`octomap` 不变），适配走
  `lite2_sim/hardware/cmu_cmd_vel_adapter.py`，复用同一条 SafetyCore Unix socket 线协议。详见
  `docs/subsystems/onboard/CMU_NAVIGATION_TRACK_20261129.md`。
- 该轨道带来一组**尚未登记**的并行实现（八叉树地面相对占据判障 vs CMU 地形高程判障；
  `navigation_height/height_projection.hpp` 被 ROS1 节点与 `cmu_lite2_bridge` 共享 include）。
  下表仍是 `test_architecture_boundaries.py:DUPLICATE_IMPLEMENTATIONS` 的 6 组镜像；把 CMU 加进登记表属于代码改动，需评审后同步两处。

## 并行实现防改错速查（修改前必看）

仓库存在 6 组登记的并行实现（由 `lite2_sim/tests/test_architecture_boundaries.py` 守护），**修改前确认你改的是生产主路径，必要时同步兼容/对端实现**：

| 能力 | 生产主实现 | 兼容/对端实现 | 注意事项 |
| --- | --- | --- | --- |
| 前沿探索 | `navigation_core/unified_frontier.py` | `host_ui/app/explore.py` | 默认走共享核心，`explore.py` 仅 `shared_core_enabled=false` 回退 |
| A* 规划 | `navigation_core/planner.py` | `host_ui/app/nav.py` | 两处 `PlanResult` 同名不同义，勿直接互换 |
| 位姿合成 | `lite2_sim/hardware/onboard_ros_ingress.py` | `host_ui/app/transports/ssh_ros_stream.py`、`ros1.py` | 改位姿完整性规则时三处需核对一致 |
| 厂商协议 | `lite2_sim/hardware/vendor_protocol.py` | `host_ui/app/protocol.py` | 跨端逐字节兼容，**改一侧必须同步另一侧** |
| 前沿默认参数 | `host_ui/app/config.py` | `explore.py`、`unified_frontier.py` | 改默认值/范围时核对三处 |
| 角度归一 | `host_ui/app/types.py` | `navigation_core/grid.py`、`pure_pursuit.py` | 纯函数重复，语义需保持一致 |

## 仿真边界

官方 MuJoCo 仿真在 `F:/airace_projects/simulation`，**不在本仓库**。不要向本仓库新增仿真场景、`mujoco` 依赖、`run_mujoco` 入口或仿真运行产物。

以下代码与仿真相邻，但被真机/上位机链路直接使用，**不得以"仿真"为由迁出**：

- `lite2_sim/controllers/sensor_capture/navigation_core/`（含 `exploration_adapters.py`、`sim_frontier_port.py`）：`host_ui` 与机载运行时直接 import。
- `navigation_benchmark/`：`scan_mujoco/`（曾含 `scan_race_benchmark.py`、`audit_flat_observation_coverage.py`
  等 10 个外部 MuJoCo 脚本/文件）已在 `2745bd2` 整体移除，不要再新建或引用；剩余 `acceptance/`、`p5_real_bag/`、
  `p6_onboard/` 是纯离线真机录包回放、部署与验收脚本（被 `host_ui` 或测试引用），不能整包外迁。
  `acceptance/p3_1_finalize.py` 里残留的 "MuJoCo" 字样是历史验收报告正文，不是当前代码依赖，按证据分级约定不改动。
- `lite2_sim/tools/replay_navigation.py`、`lite2_sim/hardware/replay_lite2_trial.py`：离线回放入口，随部署包发布。

## 常用命令

Windows 上 **git 不在 PATH**，用 `D:\Git\Git\cmd\git.exe`。本地测试虚拟环境在 `lite2_sim\.venv-host-tests\Scripts\python.exe`。

```powershell
# 1. Agent 改完代码后的秒级定向验证（优先用，避免每次跑全量覆写 .coverage）
.\lite2_sim\.venv-host-tests\Scripts\python.exe -m ruff check host_ui lite2_sim scripts
.\lite2_sim\.venv-host-tests\Scripts\python.exe -m pytest -q host_ui/tests/test_paths.py lite2_sim/tests/test_architecture_boundaries.py

# 按改动模块定向快测示例：
# - 改 TEB / 机载运行时：pytest -q lite2_sim/tests/test_teb_*.py lite2_sim/tests/test_planner_*.py lite2_sim/tests/test_onboard_runtime.py
# - 改打包脚本：pytest -q lite2_sim/tests/test_bundle_closure.py lite2_sim/tests/test_shadow_bundle.py
# - 改 benchmark / 回放：pytest -q host_ui/tests/test_matrix_audit.py host_ui/tests/test_navigation_real_data_replay.py host_ui/tests/test_p3_1_geometry.py host_ui/tests/test_p5_imu_diagnostics.py

# 2. 环境检查与全量离线回归（提交里程碑前单点运行，勿多会话并发跑以免写坏 .coverage）
python scripts/check_environment.py
python scripts/test_offline.py

# 3. 上位机 mock（必须显式 --config；示例配置录制关闭）
python host_ui/run.py --config host_ui/config.example.json --link mock --no-open

# 4. 机载（Xavier）
python -m lite2_sim.onboard --config host_ui/config.json --ledger onboard_data/tasks.json --port 8720
```

根目录 `.ignore` 已屏蔽第三方 vendor C++ 源码、大体积历史证据与权重目录，便于 ripgrep / Agent 检索降噪（不影响 Git）。

Linux 可使用 `make test`。历史真机回放数据通过 `AIRACE_REPLAY_TELEMETRY` 指定。

## 证据分级（汇报必须分档）

| 等级 | 含义 |
| --- | --- |
| VERIFIED | 有代码 + 可复现运行日志/测试数字 |
| OFFLINE-ONLY | 仅 Windows / 假数据 / WSL 下通过 |
| UNVERIFIED | 有代码，无运行证据 |
| NEEDS-HW | 只能上真机判定 |
| BLOCKED | 有证据表明当前不可行 |

**禁止**把 Mock、Shadow、仿真、离线回放说成真机成功；禁止把"无候选"说成"任务完成"。

## 安全边界（不要在未经授权时突破）

- 机载控制器不发布 ROS `/airace/cmd_vel`；运动只能经 `OnboardExecutionTransport` → Unix socket → 厂商桥（`lite2_live.py`）在租约与 SafetyCore 门禁下输出。execute 轨道已于 2026-11-21 部署，手动遥控真机 VERIFIED；**自主 GOTO 运动仍待 S0 现场验收**。
- 部署模板默认要求障碍门禁（`AIRACE_OBSTACLE_GATE=1`，`LITE2_REQUIRE_OBSTACLE_GUARD=1`），历史部署曾显式关闭；进入自主探索前必须部署 `obstacle_sensor_node` + 实测包络标定并核对服务实际环境，不得把诊断模式写成碰撞保护已启用。
- 首动 profile（`first_motion`）代码默认限制 0.10 m/s、GOTO ≤2 m、电量 ≥25%、里程 ≤2.5 m；部署档按 2026-11-22 操作员现场决定：**阶段限制（距离/电量/里程）已删除（0 = 关闭）**，导航线速度/角速度范围 **0–3 m/s / 0–3 rad/s 可调**（配置钳制与桥侧 `execution_guard` 硬上限为 3.0；桥侧需同步部署目录并重启才生效），当前导航档位 1.0 m/s / 0.5 rad/s。安全门禁（急停/状态/租约/深度/加速度）保持不变。
- 真实运动是独立的 S0 门禁轨道：需现场授权、物理急停、监护人、低速短行程。参见 `docs/subsystems/onboard/S0_REAL_ACCEPTANCE.md`。
- 操作员 2026-11-22 决定：所有速度/加速度/角速度**配置上限**按 **0–3（m/s、m/s²、rad/s）可调**。这是可配置上限，不是推荐运行速度；实际任务档位、S0 门禁与现场监护不变。厂商手册前向上限 0.6 m/s，桥侧 `execution_guard` 现有 2.0 硬上限需单独部署/重启才能到 3.0。
- 不升级 OS/ROS，不改包名/话题/TF/launch 引用。
- 旧工作区 `F:\airace` 只读，任何写入都视为事故。
- 跑上位机验收必须显式 `--config`，避免写入 `F:\airace`。

## 本地归档与构建产物

- 归档在 `F:\airace_archive\20261121\`（不进 git）。
- `.gitignore` 已忽略 `.venv-*/`、`dist/`、`tmp_test/`、`tmp/`、`runs/`、`sessions/`、`onboard_data/`、`evidence/`、`_archive/`。
- 不要用 `git clean -xfd`：会删除本地 venv、运行时账本和归档副本。

## 文档

唯一入口 [docs/README.md](docs/README.md)。设计/计划在 `docs/design/`，部署在现场清单 `docs/operations/deployment-checklist.md`，验收证据在 `docs/acceptance/`。

只读该索引列出的当前文档。旧方案、历史记录和过期审计已移到 `F:\airace_archive\20261121\docs_pruned_20261121\`（清单见该目录 `MANIFEST.md`），**不要恢复到仓库或纳入上下文**；需要查历史时查外部归档或 `git log -- docs/`。