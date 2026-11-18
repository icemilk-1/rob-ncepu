# airace_clean — Lite2 机器狗搜救导航工程（清洁工作区）

可仿真、可部署、可测试、可复现的机器人软件工程。由 `F:\airace` 经代码审计与有效代码迁移而来；旧工作区作为只读参考与回滚依据保留，**本次迁移未删除任何旧文件**。

## 重要约束
- **仿真地图仅保留官方竞赛场地** `official_course`。自定义场地（sensor_lab/ruins_reference/scan_race）留在旧工作区。
- 包名、launch 引用、话题名、TF 坐标系、依赖关系**未改动**。`lite2_sim` 整包迁移，`host_ui` 同级随迁。
- 验收状态严格分离：仿真≠实机，离线≠真机，影子≠运动。详见 `docs/audit/验收状态矩阵_20261118.md`。

## 目录布局
```
airace_clean/
├── lite2_sim/            # ROS1 包（共享导航核心+仿真+机载+视觉+任务+测试+工具），置于根以保持相对引用
├── host_ui/              # 上位机/共享 HostNode（onboard_navigation.launch 的 ../host_ui/config.json 同级依赖）
├── ros1_ws/src/vendor/   # 真机支撑栈：Lite3_Navigation / Lite3_SLAM / m-explore
├── research/rescue_vision/  # P6-VISION 权重/夹具/离线证据/smoke 数据（脚本引用路径）
├── research/mapping_replay/ # hdl_graph_slam 回放配置
├── resources/training-package-v8/.../scene/mujoco/competition-course.mjb  # 官方场地物理几何
├── navigation_benchmark/ # 审计/基准脚本 + 选定验收证据
├── configs/              # 跨模块配置索引（规范配置在包内）
├── scripts/              # 环境检查/官方测试/官方验收/catkin 部署
├── tests/                # 测试策略 + 官方专用排除清单
├── docs/                 # 架构/接口/验收 + 审计/迁移记录
├── models/               # 权重 SHA256 清单
└── simulation/           # 官方仿真入口指引
```
> 布局说明：约 8 个脚本约定“工作区根 = lite2_sim 父目录”。为不改代码路径，lite2_sim/host_ui 置于根；`ros1_ws/src` 在 Xavier 部署时经符号链接暴露包（`scripts/setup_catkin_ws.sh`，项目既定方式）。详见 `docs/audit/代码审计报告_20261118.md` §8。

## 快速开始（Windows 仿真）
```powershell
# 1. 环境（锁定 CPython 3.12）
cd F:\airace_clean\lite2_sim
uv venv --managed-python --python 3.12 --allow-existing .venv-mujoco
uv pip install --python .\.venv-mujoco\Scripts\python.exe -r requirements-mujoco.txt
uv pip install --python .\.venv-mujoco\Scripts\python.exe pytest   # 测试依赖

# 2. 环境检查（工作区根）
cd F:\airace_clean
python scripts\check_environment.py

# 3. 官方场地导航
& ./lite2_sim/.venv-mujoco/Scripts/python.exe ./lite2_sim/run_mujoco.py --scene official_course --check --headless
& ./lite2_sim/.venv-mujoco/Scripts/python.exe ./lite2_sim/run_mujoco.py --scene official_course --navigate --headless --goal-x 1.5 --goal-y 1
python scripts\run_official_acceptance.py        # check+navigate+explore 汇总

# 4. 回归
python scripts\run_tests_official.py             # 场景无关核心（官方专用）
```
视觉离线端到端（conda yolo_env，CPU）：见 `docs/acceptance/迁移验证记录_20261118.md` §5。

## Xavier 真机部署（影子，无运动权限）
1. 将整个仓库放到 Xavier（Python 控制进程导入 host_ui 与共享核心）。
2. `bash scripts/setup_catkin_ws.sh ~/catkin_ws` 创建符号链接，`catkin_make`。
3. 外部依赖（机器人已装，不在仓库）：`hdl_graph_slam`、`rslidar_pointcloud`、厂商 SDK bridge、ROS Melodic 基础包。
4. 机载 Python 3.10+ 装 `lite2_sim/requirements-onboard.txt`（NumPy<2.0，Xavier 兼容 wheel）。
5. 按 `lite2_sim/ONBOARD_ROS1.md` 与 `docs/p6_onboard/` 启动 ingress 与影子导航；**先影子，后安全实机**。
6. 视觉按 `research/rescue_vision/ONBOARD_DEPLOYMENT_CHECKLIST.md`（D435i 对齐/外参/图像时刻 TF/Xavier 时延）。

## 里程碑（Git tag）
- `nav-baseline`：官方场地导航独立仿真验证通过（check+navigate+核心回归）。**不含实机导航。**
- `vision-integrated`：YOLO 与搜救任务集成，离线端到端复现通过（15/15）。**不含真机部署。**
- `robot-validated`：Xavier 真实硬件安全测试通过。**尚未达成，无此 tag。**

## 当前验收状态（摘要）
- 已通过（仿真/离线）：官方场地 check、点目标导航（0.0957 m）、场景无关回归 89 项、机载/搜救 pytest 106 项、P6-VISION 离线 15/15。
- 未通过/待现场：自主探索（官方场地碰撞，旧工作区同样）、一切实机运动（S0 未通过）、P6-VISION 第 9 阶段真机、完整定位时效、独立 3-D 障碍门禁、SDK 控制权切换、SCAN 真机（暂停）。

## 安全边界
机载控制器不发布 SDK 指令、不发布 `/airace/cmd_vel`；`/airace/onboard/candidate` 仅诊断建议。无运动权限切换实现。任何实机运动前须现场授权、空旷平地、物理急停与监护员，按 `docs/p6_onboard/S0_REAL_ACCEPTANCE.md` 门禁逐项通过。

## 参考
- 审计与迁移：`docs/audit/{代码审计报告,迁移清单,验收状态矩阵}_20261118.md`
- 旧工作区（只读参考/回滚）：`F:\airace`