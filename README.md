# airace_clean — Lite2 机器狗搜救导航工程

Lite2 机器狗的搜救/赛道导航工作区：**Windows 上位机**、**Xavier 机载运行时**、**ROS1 接入与桥接**、
两端共用的导航核心，以及离线评测与验收证据。

- 本仓库是 **ROS1 / 机载工作区**。官方 MuJoCo 仿真**不在本仓库**（外置工作区），本仓库不引入
  `mujoco` 依赖、仿真场景或仿真运行产物。
- 旧工作区 `F:\airace` **只读**保留作历史参考，任何写入都视为事故。
- 所有"通过"结论按 [证据分级](#证据分级) 分档，仿真/影子/离线通过**不等于**实机通过。

**第一次来先读三份**：[文档索引](docs/README.md) · [工程约定 CLAUDE.md](CLAUDE.md)（路径契约与安全边界） ·
[部署与现场清单](docs/operations/deployment-checklist.md)。

---

## 1. 仓库里都是什么

按用途分四类（完整映射与判断标准见 [工作区归类](docs/design/workspace_taxonomy_20261129.md)）：

| 类别 | 目录 | 说明 |
| --- | --- | --- |
| **机载**（跑在 Xavier 上） | `lite2_sim/`、`ros1_ws/src/`、`deploy/lite2_autostart/` | 机载运行时 `python -m lite2_sim.onboard`、硬件桥接与安全门禁、TEB 配置、ROS1 支撑包、systemd 自启 |
| **上位机**（跑在操作员 Windows 上） | `host_ui/` | FastAPI + 浏览器 UI、链路传输、SafetyCore、桌面版打包脚本 |
| **离线评测**（本地跑一次出结论） | `navigation_benchmark/`、`research/` | 真机录包回放、部署/验收脚本与冻结账本 `results/`；视觉权重、夹具、建图回放配置 |
| **文档** | `docs/` | 唯一入口 [docs/README.md](docs/README.md)；`docs/acceptance/` 被代码按路径读取，**不要改名** |
| 工程支撑 | `scripts/` | 环境检查、catkin 链接、离线回归入口，两端都用 |

### 1.1 逐目录说明

```
lite2_sim/                     # 名字带 sim 是历史遗留，实际是机载生产代码
├── controllers/sensor_capture/navigation_core/   # 两端共用的导航算法（顶层包 navigation_core）
├── onboard/                   # 机载运行时、规划建议通道 planner_suggestion.py、TEB 后端
├── hardware/                  # 厂商桥 lite2_live.py、ingress、SafetyCore/门禁、TEB 适配与 yaml、launch
├── launch/ config/ scripts/ tools/ tests/
├── tools/packaging/           # 部署包构建器（导航移植包 / Shadow 包 / 视觉覆盖包）
├── tools/vision/              # 离线视觉训练与评估
└── ros1_dynamic_mapping/      # 嵌套 catkin 包（CMake 引用 ../hardware，位置不可动）

host_ui/                       # 必须与 lite2_sim 同级（app/paths.py 根锚点）
├── app/                       # HostNode、链路 transports/、SafetyCore、HTTP/WS 服务
├── web/                       # 浏览器 UI 静态根（server.py 的 WEB_DIR）
├── maps/ tests/ tools/
└── packaging/                 # Windows 桌面版：build_desktop.ps1 / install_desktop.ps1 / .spec

ros1_ws/src/                   # 真机上由 scripts/setup_catkin_ws.sh 符号链接进 catkin src/
├── cmu_lite2_bridge/          # 本仓库自研：odom+点云 → 2D 占据，供 CMU 地形栈
└── vendor/                    # Lite3_SLAM/octomap_mapping（本地补丁）、cmu_exploration（CMU 三包）

navigation_benchmark/          # 3 个脚本子包 + results/
├── acceptance/ p5_real_bag/ p6_onboard/
└── results/                   # 冻结验收账本与证据（本体入库，大文件走 .gitignore）

research/                      # rescue_vision 权重与夹具、建图回放配置
scripts/                       # check_environment.py、test_offline.py、setup_catkin_ws.sh、时钟核查
deploy/lite2_autostart/        # systemd 模板、install.sh、deploy_xavier.ps1、run_nav_stack.sh
docs/                          # 见 docs/README.md
```

> **路径契约**（会改坏代码，不要动）：`lite2_sim/`、`host_ui/`、`research/`、`navigation_benchmark/`、
> `ros1_ws/src/`、`scripts/`、`docs/` 必须是**工作区根的直接子目录**；`host_ui` 与 `lite2_sim` 同级；
> `lite2_sim/controllers/sensor_capture` 在 `sys.path` 上。代码里用 `parents[1]` / `parents[2]` 定位根，
> 套一层父目录会让这批锚点全部错位。约束与守门测试见 [CLAUDE.md](CLAUDE.md)、`lite2_sim/tests/test_architecture_boundaries.py`。

### 1.2 仓库为什么比较大（约 140 MB）

这些是**有意入库**的，不是构建垃圾：

| 路径 | 体积 | 内容 |
| --- | --- | --- |
| `research/rescue_vision/weights/` | 60 MB | 球 + 终点 H 的 YOLOv8 权重（`.pt` / `.onnx`，7 个文件），离线复现与机载部署都要 |
| `ros1_ws/src/vendor/` | 29 MB | octomap_mapping（含本地补丁）与 CMU `local_planner`/`terrain_analysis` 三包 |
| `docs/acceptance/evidence/` | 21 MB | 11-19 起各批现场验收证据（含 14 MB 的 T4 1 Hz 时间线 dump），**证据本体入库** |
| `docs/vendor/` | 21 MB | 厂商 PDF 原件（感知开发手册、软件接口文档） |

`tmp/`、`dist/`、`runs/`、`sessions/`、`onboard_data/`、`.venv-*/` 均在 `.gitignore` 中，不入库。

---

## 2. 环境准备

**Windows**（上位机 / 本地测试）

- Git 不在 PATH，用 `D:\Git\Git\cmd\git.exe`。
- Python **3.12.4**（本机 Anaconda 可用）。测试用独立 venv，路径固定为
  `lite2_sim\.venv-host-tests\Scripts\python.exe`：

```powershell
python -m venv lite2_sim\.venv-host-tests
.\lite2_sim\.venv-host-tests\Scripts\python.exe -m pip install -r requirements-test.txt
```

- 上位机运行依赖（与测试依赖分开）：`python -m pip install -r host_ui/requirements-host-ui.txt`。

**Linux / WSL**（离线回归）

```bash
python3 -m venv .venv && . .venv/bin/activate
pip install -r requirements-test.txt
make test
```

**Xavier**（机载）：ROS Melodic + Python 2.7 用于 ingress/桥接，机上另装
`hdl_graph_slam`、`rslidar_pointcloud`、厂商 SDK bridge；Python 3 运行时用
`lite2_sim/requirements-onboard-lock.txt`（带哈希）安装。详见 [部署清单](docs/operations/deployment-checklist.md)。

---

## 3. 上位机怎么操作

完整操作手册（界面分区、链路参数、只读模式、故障排查）在 [host_ui/README.md](host_ui/README.md)，这里给可用流程。

### 3.1 无机器人：mock 链路先跑通

```powershell
python scripts/check_environment.py
python host_ui/run.py --config host_ui/config.example.json --link mock --no-open
```

浏览器打开 <http://127.0.0.1:8710/>（默认 `web.host=127.0.0.1` / `web.port=8710`）。

**必须显式传 `--config`**：不传会读桌面持久配置 `%LOCALAPPDATA%\Lite2HostUI\host_ui\config.json`，
其中录制开关可能开启且目录指向旧工作区 `F:\airace`——这会直接写入只读工作区。

mock 下可完整演练：地图点选目标 → A* 规划 → 自动前往；D-pad/WASD 手动操控；急停/复位；
使能/站立/趴下（模拟）；断线重连；四个工作区（传感器 / 导航操控 / 设备设置 / 日志诊断）。

键盘：按住 `W/A/S/D` 或方向键点动、松开立即零速；`Space` 立即停车；`Esc` 急停锁存。

### 3.2 实机：`--link ssh_ros`

```powershell
python host_ui/run.py --config host_ui/config.json --link ssh_ros --no-open
```

前置条件（缺一不可）：

1. 与机器人同网段；`config.json` 里 `link.options` 的 SSH 主机/用户与 `web.token` 正确。
2. 机载 nav-stack 已按 [部署清单](docs/operations/deployment-checklist.md) 起好（TEB、障碍门禁、自启三单元）。
3. 机器人**时钟已校时**（实测曾为 2018 年，会让录包时间轴失效）。
4. 物理急停在手、场地清空、有人监护。

### 3.3 UI 上的标准操作顺序

```text
上电（趴下 basic=1）
  → 站立（basic=6）
  → 使能（/airace/prepare：移动模式 + 自动模式 ACK）
  → 手动 / 导航运动（机载硬限幅 + 上位机一层限幅）
  → 立即停车（Space 或按钮，零速连续下发）
  → 解除（/airace/disarm，回到手动站立模式）
  → 趴下（basic=1）
```

- **急停**：红色「急停」或 `Esc` → 上位机 SafetyCore 锁存零速，同时请求机载代发厂商急停
  `0x21010C0E`；确认现场安全后**长按 ≥1.2 s 复位**，复位后必须重新按住方向键才会动。
- **只读接收模式**：只订阅不下发，用于体检和录包；适合"上机但不运动"的场合。
- **桌面版**：`host_ui/packaging/build_desktop.ps1` 构建，`install_desktop.ps1` 安装；
  使用说明见 [桌面版使用说明](docs/subsystems/host_ui/桌面版使用说明.md)。

### 3.4 现场安全规范（必须）

- 物理急停/遥控器必须有人持有；上位机只是辅助。
- 首次运动：清空场地、有人监护、限幅从小值起（手动默认 0.10 m/s）。
- **命令归零 ≠ 实际停稳**：按实测速度、端到端延迟与停车距离验收（历史出现过零速后仍漂移 0.052 m）。
- 用 `taskkill /F` 杀掉上位机进程，实测机器人停稳时间/距离；不达标必须在机载侧加超时停车或改用物理急停。
- 自主运动另属 **S0 门禁轨道**（现场授权 + 物理急停 + 监护人 + 低速短行程），见
  [S0 实机验收](docs/subsystems/onboard/S0_REAL_ACCEPTANCE.md)。

---

## 4. 测试流程

分四层，**从快到慢**，按改动范围选最小的那层：

### 4.1 秒级定向（改完代码就跑）

```powershell
.\lite2_sim\.venv-host-tests\Scripts\python.exe -m ruff check host_ui lite2_sim scripts
.\lite2_sim\.venv-host-tests\Scripts\python.exe -m pytest -q host_ui/tests/test_paths.py lite2_sim/tests/test_architecture_boundaries.py
```

### 4.2 按模块定向

```powershell
# TEB / 机载运行时
.\lite2_sim\.venv-host-tests\Scripts\python.exe -m pytest -q lite2_sim/tests/test_teb_*.py lite2_sim/tests/test_planner_*.py lite2_sim/tests/test_onboard_runtime.py
# 打包
.\lite2_sim\.venv-host-tests\Scripts\python.exe -m pytest -q lite2_sim/tests/test_bundle_closure.py lite2_sim/tests/test_shadow_bundle.py
# benchmark / 回放
.\lite2_sim\.venv-host-tests\Scripts\python.exe -m pytest -q host_ui/tests/test_matrix_audit.py host_ui/tests/test_navigation_real_data_replay.py host_ui/tests/test_p3_1_geometry.py host_ui/tests/test_p5_imu_diagnostics.py
```

### 4.3 全量离线回归（提交里程碑前）

```powershell
python scripts/check_environment.py
python scripts/test_offline.py      # ruff + host_ui 套件 + lite2_sim 套件 + performance + 前端离线检查 + 覆盖率
```

Linux 等价命令：`make test`。

- **串行**：`test_offline.py` 用 `check=True` 串行执行，host 套件一红就中断，**lite2 套件不会跑**——
  报告里要写清这一轮实际只跑了哪一段。
- **不要多会话并发跑全量**：共享的 `.coverage` 会被并发写坏，出现"瞬时失败"假象。全量单点执行。
- 当前基线（2026-12-01，`nav.inflate_m=0.45` 口径，Python 3.12.4 / pytest 7.4.4）：
  **host_ui 858 passed / 2 skipped，lite2_sim 550 passed / 18 skipped，performance 1 passed，覆盖率 76%**。
  数字以实际输出为准，不要照抄进验收报告。
- 前端/离线检查项（探索 START、任务身份、租约显示、自动建图显示等）由 `scripts/test_offline.py` 末尾执行。

### 4.4 真机验收（需现场授权，助手不代跑）

```powershell
# 只读体检：链路/帧率/深度心跳/电量/basic/急停/版本
python host_ui/tools/real_robot_acceptance.py --out tmp/host_ui_real_acceptance.json

# 运动验收（必须在场监护、持物理急停；默认 0.05 m/s）
python host_ui/tools/real_robot_acceptance.py --allow-motion --confirm "现场有人监护" --speed 0.05
```

历史真机回放数据通过环境变量 `AIRACE_REPLAY_TELEMETRY` 指向本地归档的 `telemetry.jsonl`。

---

## 5. 机载运行（Xavier）

```bash
cd <deploy root>            # 必须包含 lite2_sim/hardware、deploy/lite2_autostart、host_ui/config.json
python -m lite2_sim.onboard --config host_ui/config.json --ledger onboard_data/tasks.json --port 8720
```

- 机载控制器**不发布** ROS `/airace/cmd_vel`；运动只能经 `OnboardExecutionTransport` → Unix socket →
  厂商桥 `lite2_live.py`，在租约与 SafetyCore 门禁下输出。
- 导航默认 `move_base` + TEB（配置在 `lite2_sim/hardware/teb/`）。另有一条**未部署**的 CMU
  `local_planner` 备选轨，靠 `LITE2_PLANNER_BACKEND=cmu` / `LITE2_MAPPING_BACKEND=cmu` 启用，
  见 [CMU 导航轨](docs/subsystems/onboard/CMU_NAVIGATION_TRACK_20261129.md)。
- 部署模板默认要求障碍门禁（`AIRACE_OBSTACLE_GATE=1`、`LITE2_REQUIRE_OBSTACLE_GUARD=1`）；
  进入自主探索前必须部署 `obstacle_sensor_node` 并完成**实测包络标定**，不得把诊断模式写成碰撞保护已启用。
- 完整前置、systemd 安装、回滚：见 [部署与现场清单](docs/operations/deployment-checklist.md)。

---

## 6. 证据分级（汇报必须分档）

| 等级 | 含义 |
| --- | --- |
| VERIFIED | 有代码 + 可复现运行日志/测试数字，且与描述一致 |
| OFFLINE-ONLY | 仅在 Windows / 假数据 / 离线回放下通过 |
| UNVERIFIED | 有代码，无运行证据 |
| NEEDS-HW | 只能上真机判定 |
| BLOCKED | 有明确证据表明当前不可行 |

**禁止**把 Mock、Shadow、仿真、离线回放说成真机成功；禁止把"无候选"说成"任务完成"。

### 当前状态摘要（截至 2026-12-01）

- **VERIFIED（真机）**：四单元自启、站立/趴下、急停→网页复位、claim→arm、手动遥控 ≤0.10 m/s（2026-11-21）；
  自主 GOTO 1 m / 2 m 到点（2026-11-22 run9/run14，人工升级口径，`sdk_stop_confirmed` 仍 OPEN）。
- **OFFLINE-ONLY**：全量离线回归（见 §4.3）、赛道任务离线回放、视觉第 8 阶段、CMU 轨契约。
- **NEEDS-HW / 未收口**：S0 实机运动门禁（5 项）、机身包络与 TEB 安全距离标定、定位/建图受压侧 TF 时效、
  断网停车复测、视觉第 9 阶段、CMU 轨 catkin 编译与真机运行。
- 逐项边界见 [现场验收状态摘要](docs/audit/现场验收状态摘要_20261123.md) 与
  [验收状态矩阵](docs/audit/验收状态矩阵_20261118.md)。

---

## 7. 许可与归档

- 仓库许可：[LICENSE](LICENSE)；第三方组件与许可来源：[THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md)。
- 历史文档、旧计划与过期审计已移到 `F:\airace_archive\20261121\docs_pruned_20261121\`（本机归档，不入库），
  查历史用 `git log -- docs/` 或外部归档，不要恢复进仓库。
- 部署产物 `dist/`、运行时数据 `runs/` `sessions/` `onboard_data/` 不入库。
