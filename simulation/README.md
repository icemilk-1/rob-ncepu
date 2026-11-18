# 仿真入口（仅官方地图）

按用户约束，新工作区**只保留官方竞赛场地** `official_course`。自定义场地（sensor_lab、ruins_reference、scan_race）的配置、Webots world 与几何评审保留在旧工作区 `F:\airace`，不随迁。

## 为什么仿真资产在 lite2_sim 包内
`lite2_sim` 是单一共享 ROS1 包，MuJoCo 入口 `run_mujoco.py`、场景构建 `tools/prepare_mujoco.py`、官方几何 `tools/official_geometry.py`、机器人模型缓存 `mujoco/models/` 与 `assets/` 之间存在相对引用，且与机载/导航共享 `navigation_core`。拆分会破坏包完整性与引用，故仿真资产留在包内（符合“不强迫拆包/改名”）。本目录为入口指引。

## 环境（Windows，锁定 CPython 3.12）
```powershell
Set-Location F:\airace_clean\lite2_sim
uv venv --managed-python --python 3.12 --allow-existing .venv-mujoco
uv pip install --python .\.venv-mujoco\Scripts\python.exe -r requirements-mujoco.txt
```
`run_mujoco.py` 启动时校验精确版本：mujoco==3.17.0, numpy==2.5.4, Pillow==13.0.0, trimesh==5.2.0, pycollada==0.9.3，且 Python 3.12。

## 官方场地命令（工作区根 F:\airace_clean）
```powershell
& ./lite2_sim/.venv-mujoco/Scripts/python.exe ./lite2_sim/run_mujoco.py --scene official_course --check --headless
& ./lite2_sim/.venv-mujoco/Scripts/python.exe ./lite2_sim/run_mujoco.py --scene official_course --navigate --headless --goal-x 1.5 --goal-y 1
& ./lite2_sim/.venv-mujoco/Scripts/python.exe ./lite2_sim/run_mujoco.py --scene official_course --explore --headless
```
默认场景已改为 `official_course`。官方场地无课程检查点，`--course` 会明确报错；用 `--navigate`/`--explore`。目标坐标用官方场地物理坐标，需选在适合 Lite2 通行区域。

## 历史验收（旧工作区证据，已随迁摘要）
2026-11-16 官方场地 (1,1)→(1.5,1) 导航到达，误差≈0.096 m，碰撞 0；0.33 m 机身高度复验通过。证据：`navigation_benchmark/results/official_scene_20261116_171101`、`docs/audit/代码审计报告_20261118.md` §5。

## Webots 说明
Webots 入口代码（`run.py`、`controllers/sensor_capture/`、`protos/`）保留，但其自定义 world 不随迁，故新工作区无可用 Webots 场景。如需 Webots 研究，回旧工作区运行。
