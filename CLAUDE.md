# 工程约定（CLAUDE.md）

Lite2 机器狗搜救导航工程。本仓库是 **ROS1/机载工作区**；官方 MuJoCo 仿真在 `F:/airace_projects/simulation`。

## 路径契约（改目录前必读）

以下目录必须保持为**工作区根的直接子目录**，否则代码里的 `parents[2]` / `parents[1]` 锚点会失效：

| 目录 | 原因 |
| --- | --- |
| `lite2_sim/` | ROS1 包；被 `scripts/setup_catkin_ws.sh` 链接进 catkin `src/` |
| `host_ui/` | `host_ui/app/paths.py:13` 的根锚点；launch 默认 `$(find lite2_sim)/../host_ui/config.json` |
| `research/` | 被 `check_environment.py`、bundle 构建器和测试直接引用 |
| `navigation_benchmark/` | 脚本用 `parents[1]` 定位根；内部有裸 `p5_*`/`p6_*` import |
| `scripts/` | `check_environment.py` 用 `parents[1]` 定位根 |
| `docs/` | `docs/acceptance/` 是代码读取的证据路径，**不要改名** |

其他固定路径：
- `lite2_sim/controllers/sensor_capture` 必须在 `sys.path` 上（`navigation_core` 是顶层包）。
- `lite2_sim/ros1_dynamic_mapping` 必须留在 `lite2_sim/` 内（CMake 引用 `../hardware`）。
- `host_ui/config.json` 是 launch 默认配置，含 `token` 字段；不要移动或复制到文档/归档。
- 部署根必须包含 `lite2_sim/hardware`、`deploy/lite2_autostart`、`host_ui/config.json`。
- `host_ui/web` 是 HTTP 静态根（`server.py` 的 `WEB_DIR`），不要移动。

## 常用命令

Windows 上 **git 不在 PATH**，用 `D:\Git\Git\cmd\git.exe`。

```powershell
python scripts/check_environment.py

# 回归
.\lite2_sim\.venv-host-tests\Scripts\python.exe -m pytest host_ui/tests -q
.\lite2_sim\.venv-host-tests\Scripts\python.exe -m pytest lite2_sim/tests -q
node host_ui/tests/communication_frontend.cjs

# 上位机 mock（必须显式 --config；示例配置录制关闭）
python host_ui/run.py --config host_ui/config.example.json --link mock --no-open

# 机载（Xavier）
python -m lite2_sim.onboard --config host_ui/config.json --ledger onboard_data/tasks.json --port 8720
```

已知基线：`host_ui/tests` 有 4 项既有失败（2 项缺 `host_ui/sessions/.../telemetry.jsonl`、2 项鉴权/凭据环境差异）。
`lite2_sim/tests` 全量在 Windows 上可能挂起，验证时优先跑定向子集。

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

- 机载控制器不发布 SDK 指令、不发布 `/airace/cmd_vel`；运动输出按设计关闭。
- 真实运动是独立的 S0 门禁轨道：需现场授权、物理急停、监护人、低速短行程。参见 `docs/subsystems/onboard/S0_REAL_ACCEPTANCE.md`。
- 不升级 OS/ROS，不改包名/话题/TF/launch 引用。
- 旧工作区 `F:\airace` 只读，任何写入都视为事故。
- 跑上位机验收必须显式 `--config`，避免写入 `F:\airace`。

## 本地归档与构建产物

- 归档在 `F:\airace_archive\20261121\`（不进 git）。
- `.gitignore` 已忽略 `.venv-*/`、`dist/`、`tmp_test/`、`tmp/`、`runs/`、`sessions/`、`onboard_data/`、`evidence/`、`_archive/`。
- 不要用 `git clean -xfd`：会删除本地 venv、运行时账本和归档副本。

## 文档

唯一入口 [docs/README.md](docs/README.md)。设计/计划在 `docs/design/`，部署在现场清单 `docs/operations/deployment-checklist.md`，验收证据在 `docs/acceptance/`。