# airace_clean — Lite2 机器狗搜救导航工程

本工作区包含 Lite2 上位机、机载影子导航、ROS1 接入、共享导航核心和基准/审计脚本。
**官方场地仿真不在本仓库**，已迁到 [F:/airace_projects/simulation](F:/airace_projects/simulation/README.md)；旧工作区 `F:\airace` 只读保留作历史参考。

## 仿真边界

仿真器与真机/上位机代码分开维护。仓库内与仿真相邻的代码属于共享实现或验收证据，**不要整块外迁**：

| 位置 | 性质 | 处理 |
| --- | --- | --- |
| `lite2_sim/controllers/sensor_capture/navigation_core/` | 上位机与机载共用的导航算法；`exploration_adapters.py`、`sim_frontier_port.py` 是 MuJoCo 算法的 Host 侧适配 | 保留；`host_ui` 与机载运行时直接 import |
| `navigation_benchmark/` | 按 `acceptance/`、`p5_real_bag/`、`p6_onboard/`、`scan_mujoco/` 分组；其中 `scan_mujoco/` 含两个 MuJoCo 脚本，其余为真机录包/验收与证据（`results/`） | 不能整包外迁 |
| `lite2_sim/tools/replay_navigation.py`、`lite2_sim/hardware/replay_lite2_trial.py` | 离线回放入口 | 保留，随部署包发布 |

规则：新增 MuJoCo 场景、`mujoco` 依赖、`run_mujoco` 入口或仿真运行目录，请放到外部仿真工作区；本仓库只保留共享算法、上位机/机载运行时和验收证据。仿真通过不等于实机通过。

## 目录地图

```
airace_clean/
├── lite2_sim/                # ROS1 主包：共享导航核心、机载运行时、硬件桥接、测试与工具
│   ├── controllers/sensor_capture/navigation_core/   # 仿真/机载共用的单一导航实现
│   ├── onboard/              # 机载运行时（python -m lite2_sim.onboard）与统一规划建议通道
│   ├── hardware/             # 桥接/ingress/安全门禁/TEB 适配/launch/systemd 模板
│   ├── tools/                # 随包回放工具 + packaging/（打包构建器）+ vision/（离线视觉训练）
│   ├── launch/ config/ scripts/ tests/
│   └── ros1_dynamic_mapping/ # 嵌套 catkin 包（保持相对布局）
├── host_ui/                  # Windows 上位机 + 共享 HostNode（必须与 lite2_sim 同级）
│   ├── app/ web/ tools/ tests/ maps/
│   └── packaging/            # Windows 桌面版打包脚本（build/install/.spec/TerminalWindow.cs）
├── research/                 # 视觉权重/夹具/离线证据、建图回放配置
├── navigation_benchmark/     # 分组基准与回放（acceptance/ p5_real_bag/ p6_onboard/ scan_mujoco/）+ results/
├── ros1_ws/src/              # 真机 ROS1 支撑包：vendor/Lite3_SLAM（octomap_mapping）、cmu_exploration 与 cmu_lite2_bridge
├── scripts/                  # 环境检查、时钟核查、catkin 链接、离线回归
├── deploy/lite2_autostart/   # 开机自启：systemd 模板、安装/回滚、Xavier 同步
├── dist/                     # 冻结部署包（现场清单引用，不入 git）
└── docs/                     # 唯一文档入口，见 docs/README.md（已清理过期调研与旧计划）
```

> **路径契约**：`lite2_sim/`、`host_ui/`、`research/`、`navigation_benchmark/`、`scripts/` 必须保持为工作区根的直接子目录；`host_ui` 必须与 `lite2_sim` 同级；`lite2_sim/controllers/sensor_capture` 必须在 `sys.path` 上。`ros1_ws/src` 在 Xavier 上通过 `scripts/setup_catkin_ws.sh` 符号链接暴露包。详见 [docs/design/architecture_audit.md](docs/design/architecture_audit.md) 与 `host_ui/tests/test_paths.py`。

## 三条运行路径

### 1. 官方场地仿真（外部工作区）
```powershell
cd F:\airace_projects\simulation
.\lite2_sim\.venv-mujoco\Scripts\python.exe .\lite2_sim\run_mujoco.py --scene official_course --headless --check
.\scripts\run_official_acceptance.py     # check + navigate + explore
```

### 2. Windows 上位机
```powershell
python scripts/check_environment.py
python host_ui/run.py --link mock --config host_ui/config.example.json --no-open
# 实机：--link ssh_ros --config host_ui/config.json
```
必须显式传 `--config`，否则会读取 `%LOCALAPPDATA%\Lite2HostUI` 下的持久配置（录制开关可能指向旧工作区）。
入口与链路说明见 [host_ui/README.md](host_ui/README.md)。

### 3. 机载导航（Xavier，execute 轨道）
```bash
cd <deploy root>
python -m lite2_sim.onboard --config host_ui/config.json --ledger onboard_data/tasks.json --port 8720
```
现场部署、只读前置、systemd 安装与回滚：[docs/operations/deployment-checklist.md](docs/operations/deployment-checklist.md)。
外部依赖（机器人已装，不在仓库）：`hdl_graph_slam`、`rslidar_pointcloud`、厂商 SDK bridge、ROS Melodic 基础包。

## 统一测试、打包与部署

使用 Python 3.10+ 和 Node.js，安装测试依赖后运行：

```sh
python -m pip install -r requirements-test.txt
make test
```

Windows 环境可用 `python scripts/test_offline.py` 执行同一套检查。历史真机回放可通过
`AIRACE_REPLAY_TELEMETRY` 指向本地归档的原始 `telemetry.jsonl`。

`make bundle BUNDLE_ROOT=dist/lite2-bundles` 生成导航移植包、机载 Shadow 包与搜救视觉覆盖包。
Xavier 服务安装使用 [现场部署清单](docs/operations/deployment-checklist.md)。
机载主入口为 `python -m lite2_sim.onboard`，`python -m lite2_sim` 调用同一入口。

上位机默认启用共享导航核心，由 `unified_frontier.py` 负责前沿状态机，
`exploration_grid.py` 负责栅格搜索，`exploration_adapters.py` 连接仿真。
`sim_ported` 供算法对照。显式设置 `explore.shared_core_enabled=false` 可复现旧上位机路径。
`planner.py` 对应既有仿真会话的 A* 实现。

仓库许可见 [LICENSE](LICENSE)，第三方组件见 [许可声明](THIRD_PARTY_NOTICES.md)。

## 验收状态（摘要，不得合并口径）

- **已通过（仿真/离线）**：官方场地 check 与点目标导航（0.0957 m）、场景无关核心回归、机载/搜救 pytest、P6-VISION 第 8 阶段离线 15/15。
- **OFFLINE-ONLY**：上位机全量 pytest（既有 4 项失败，含缺失的历史 session 夹具）；机载影子在 WSL/Windows 的联测。
- **NEEDS-HW**：Xavier/aarch64 启动、断连停车、定位完整时效、P6-VISION 第 9 阶段、自主 GOTO 运动（S0）。
- **VERIFIED（真机）**：开机自启三单元、站/趴、急停→网页复位→固件恢复、claim→arm、手动遥控 ≤0.10 m/s（2026-11-21，见 [两小时交付记录](docs/acceptance/两小时交付_20261121.md)）。手动遥控通过 ≠ 自主运动验收。
- **BLOCKED / 未通过**：实机运动（S0 全项）、SDK 控制权切换、独立 3-D 障碍门禁、自主探索功能指标（覆盖不足/提前完成）。
- 详细矩阵：[docs/audit/验收状态矩阵_20261118.md](docs/audit/验收状态矩阵_20261118.md)。仿真通过 ≠ 实机通过，影子运行 ≠ 运动验收。

## 安全边界

机载控制器不发布 ROS `/airace/cmd_vel`；execute 模式下运动经 Unix socket → 厂商桥在租约/SafetyCore 门禁下输出，`/airace/onboard/candidate` 仅在 shadow 模式作为诊断。手动遥控已于 2026-11-21 真机验证；自主 GOTO 运动仍未通过 S0。障碍门禁按操作员决定暂时关闭，进入自主探索前必须部署障碍节点与标定并重新开启。
任何实机运动前须现场授权、空旷平地、物理急停与监护员，并按 [S0 实机门禁](docs/subsystems/onboard/S0_REAL_ACCEPTANCE.md) 逐项通过。

## 归档与里程碑

- 本地大件（`tmp_test/`、`tmp/`、`legacy/`、重复 venv、下载的 aarch64 runtime）与过期文档/旧计划已移到 `F:\airace_archive\20261121\`（文档子目录 `docs_pruned_20261121\`），不进入 git。
- 2026-11-23 交付前清理：退役的 `lite2_console/`、`onboard_lite/`、两个旧 `.spec` 与 `tmp/`、`tmp_test/`、`airace-nav2-rosbags/` 已移到 `F:\airace_archive\20261123_cleanup\`；测试写进 `host_ui/maps` 的产物已修复并清理。
- Git tag：`nav-baseline`（官方场地仿真）、`vision-integrated`（视觉离线）；`robot-validated` 尚未达成。
- 文档入口：[docs/README.md](docs/README.md)。

## 参考

- 架构与验收：[架构审计](docs/design/architecture_audit.md) · [验收状态矩阵](docs/audit/验收状态矩阵_20261118.md)；过期审计与迁移清单已归档。
- 旧工作区（只读参考/回滚）：`F:\airace`