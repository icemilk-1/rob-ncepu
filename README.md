# airace_clean — Lite2 机器狗搜救导航工程

本工作区包含 Lite2 上位机、机载影子导航、ROS1 接入、共享导航核心和基准/审计脚本。
**官方场地仿真不在本仓库**，已迁到 [F:/airace_projects/simulation](F:/airace_projects/simulation/README.md)；旧工作区 `F:\airace` 只读保留作历史参考。

## 目录地图

```
airace_clean/
├── lite2_sim/                # ROS1 主包：共享导航核心、机载运行时、硬件桥接、测试与工具
│   ├── controllers/sensor_capture/navigation_core/   # 仿真/机载共用的单一导航实现
│   ├── onboard/              # 机载运行时（python -m lite2_sim.onboard）
│   ├── hardware/             # 桥接/ingress/安全门禁/launch/systemd 模板
│   ├── launch/ config/ scripts/ tests/ tools/
│   └── ros1_dynamic_mapping/ # 嵌套 catkin 包（保持相对布局）
├── host_ui/                  # Windows 上位机 + 共享 HostNode（必须与 lite2_sim 同级）
├── research/                 # 视觉权重/夹具/离线证据、建图回放配置
├── navigation_benchmark/     # 审计/基准/回放脚本 + 选定证据
├── ros1_ws/src/vendor/       # 真机支撑栈：Lite3_Navigation / Lite3_SLAM / m-explore
├── scripts/                  # 环境检查、时钟核查、catkin 链接、systemd 安装
├── deploy/lite2_autostart/   # 开机自启：systemd 模板、安装/回滚、Xavier 同步
├── onboard_lite/             # 机载 HTTP 入口的兼容包装（旧入口）
├── lite2_console/            # 轻量网页控制台的静态资源 + Windows 快捷方式
├── dist/                     # 两个冻结部署包（现场清单引用）
└── docs/                     # 唯一文档入口，见 docs/README.md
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

### 3. 机载影子导航（Xavier，无运动权限）
```bash
cd <deploy root>
python -m lite2_sim.onboard --config host_ui/config.json --ledger onboard_data/tasks.json --port 8720
```
现场部署、只读前置、systemd 安装与回滚：[docs/operations/deployment-checklist.md](docs/operations/deployment-checklist.md)。
外部依赖（机器人已装，不在仓库）：`hdl_graph_slam`、`rslidar_pointcloud`、厂商 SDK bridge、ROS Melodic 基础包。

## 测试

```powershell
# 上位机（跨包测试 venv）
.\lite2_sim\.venv-host-tests\Scripts\python.exe -m pytest host_ui/tests -q

# 机载/共享核心（pytest 才能收集全部用例；run_tests.py 只覆盖 unittest 用例）
.\lite2_sim\.venv-host-tests\Scripts\python.exe -m pytest lite2_sim/tests -q

# 前端契约
node host_ui/tests/communication_frontend.cjs
```
测试策略与已知失败见 [docs/design/testing.md](docs/design/testing.md)。

## 验收状态（摘要，不得合并口径）

- **已通过（仿真/离线）**：官方场地 check 与点目标导航（0.0957 m）、场景无关核心回归、机载/搜救 pytest、P6-VISION 第 8 阶段离线 15/15。
- **OFFLINE-ONLY**：上位机全量 pytest（既有 4 项失败，含缺失的历史 session 夹具）；机载影子在 WSL/Windows 的联测。
- **NEEDS-HW**：Xavier/aarch64 启动、断连停车、定位完整时效、P6-VISION 第 9 阶段。
- **BLOCKED / 未通过**：实机运动（S0 全项）、SDK 控制权切换、独立 3-D 障碍门禁、自主探索功能指标（覆盖不足/提前完成）。
- 详细矩阵：[docs/audit/验收状态矩阵_20261118.md](docs/audit/验收状态矩阵_20261118.md)。仿真通过 ≠ 实机通过，影子运行 ≠ 运动验收。

## 安全边界

机载控制器不发布 SDK 指令、不发布 `/airace/cmd_vel`；`/airace/onboard/candidate` 仅诊断建议。无运动权限切换实现。
任何实机运动前须现场授权、空旷平地、物理急停与监护员，并按 [S0 实机门禁](docs/subsystems/onboard/S0_REAL_ACCEPTANCE.md) 逐项通过。

## 归档与里程碑

- 本地大件（`tmp_test/`、`tmp/`、`legacy/`、重复 venv、下载的 aarch64 runtime）已移到 `F:\airace_archive\20261121\`，不进入 git。
- Git tag：`nav-baseline`（官方场地仿真）、`vision-integrated`（视觉离线）；`robot-validated` 尚未达成。
- 文档入口：[docs/README.md](docs/README.md)。

## 参考

- 审计与迁移：[代码审计报告](docs/audit/代码审计报告_20261118.md) · [迁移清单](docs/audit/迁移清单_20261118.md) · [验收状态矩阵](docs/audit/验收状态矩阵_20261118.md)
- 旧工作区（只读参考/回滚）：`F:\airace`