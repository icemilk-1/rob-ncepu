# Lite2 机器狗自主探索与搜救导航

本项目把云深处 Lite2、激光雷达和 RealSense 深度相机接入同一套搜救任务。Jetson Xavier 负责建图、规划和视觉推理，操作员通过浏览器查看地图、检测画面和任务状态。任务目标是在探索途中发现并上报足球，在终点识别到 H 标志并满足结束条件后停止探索。

**当前机载配置采用 10 Hz 雷达前端和 5 Hz TensorRT 视觉检测。** 这套组合已经在静止真机上测过。足球的地图坐标、运动中识别 H 后结束探索，以及自主通过整段斜坡，仍需分别验收。

[比赛真机测试手册](docs/operations/field-rehearsal.md) · [本地启动](#本地启动) · [真机实测](#真机实测) · [部署与现场清单](docs/operations/deployment-checklist.md) · [文档索引](docs/README.md)

## 本地启动

在 Windows 上可先用 mock 链路打开完整的上位机界面。准备 Python 3.12，在仓库根目录用 PowerShell 执行：

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r host_ui/requirements-host-ui.txt
.\.venv\Scripts\python.exe host_ui/run.py --config host_ui/config.example.json --link mock --no-open
```

浏览器打开 **http://127.0.0.1:8710/**。可以从导航页选择地图上的目标，查看规划路线，再到诊断页看任务状态。显式指定示例配置可避免加载桌面版上次保存的真机连接参数。连接真机、使用只读模式和操作急停的步骤见[上位机手册](host_ui/README.md)。

## 从传感器到任务结果

| 链路 | 工作过程 | 关键输出 |
| --- | --- | --- |
| 激光建图 | 过滤机身回波，按相邻扫描的有效时间戳去重。SLAM 预处理和局部地形裁剪共用去重结果，OctoMap 将三维占据投影成二维地图。 | 去重点云 `/airace/slam_points`、预处理点云 `/filtered_points`、二维地图 `/projected_map` |
| 探索导航 | 探索模块选择目标，ROS1 `move_base` 使用全局规划和 TEB 局部规划。机载运行时检查控制租约和安全门禁，通过厂商桥执行运动。 | 路线、导航状态、机载控制记录 |
| 搜救视觉 | Xavier 在彩色图上推理足球和 H，发布候选框、类别和置信度。足球投影到地图还需要对齐深度、相机内参和图像时刻的相机到地图变换。 | `/rescue/detections`、带框预览、目标上报记录 |

视觉取用对齐深度图，机载配置关闭了彩色点云输出。操作员预览最多约 2 帧/秒，检测事件独立以约 5 Hz 发布。模型权重见[视觉模型目录](research/rescue_vision/weights/)，推理入口和图像限频服务见[Xavier 视觉启动配置](deploy/lite2_autostart/rescue_vision/)。其中 `start.sh` 供已有的机载发布目录使用，同目录需具备可用的 `worker.py` 和适配目标 Xavier 的 `ball.engine`。

## 真机实测

2026-12-01 在同一台 Xavier 上进行了静止对照。5 Hz 配置采样 30 秒，10 Hz 配置连续采样两个 30 秒窗口。CPU 百分比以一个 CPU 核为 100%。

| 指标 | 视觉目标 5 Hz（现用） | 视觉目标 10 Hz |
| --- | ---: | ---: |
| 检测事件实际频率 | 4.93 Hz | 9.96～9.99 Hz |
| 视觉 worker CPU | 17.0% | 31.6%～31.8% |
| SLAM 预处理输出 | 9.99 Hz | 9.99 Hz |
| 二维地图刷新 | 9.92 Hz | 9.56～9.66 Hz |
| 机载控制周期 p95 | 69.5 ms | 81.2～85.4 ms |

5 Hz 配置给控制和建图留出了更多 CPU 余量。两组采样的控制周期 p95 都超过了 25 Hz 控制环对应的 40 ms；同期其他机载进程负载也有变化。表中数据适用于这次静止采样。

| 待验收项 | 当前边界 |
| --- | --- |
| 足球地图定位 | 真机已有检测候选。图像时间戳处的机身 TF 和相机 TF 分属两棵树，需要补齐实测安装外参，再用已知球位验证误差。 |
| H 结束探索 | 检测器和结束条件已接入，还需在运动中验证连续识别、结束事件和实际停稳。 |
| 自主过坡 | 已观察到坡面部分被写入全局占据图。坡前目标可规划，整段坡的连续规划和实机通过仍待验证。 |

## 按任务找代码

| 要做的事 | 入口 |
| --- | --- |
| 调整地图、图传或操作界面 | [上位机](host_ui/) · [浏览器前端](host_ui/web/) |
| 调整探索、规划与任务状态 | [机载运行时](lite2_sim/onboard/) · [共享导航核心](lite2_sim/controllers/sensor_capture/navigation_core/) |
| 排查雷达、地形分类或 TEB | [建图 launch](lite2_sim/hardware/navigation_mapping.launch) · [时间戳去重节点](lite2_sim/scripts/lidar_stamp_dedup.py) · [TEB 配置](lite2_sim/hardware/teb/) |
| 部署或回退 Xavier 服务 | [机载启动脚本](deploy/lite2_autostart/) · [ROS1 支撑包](ros1_ws/src/) · [现场清单](docs/operations/deployment-checklist.md) |
| 回放数据、检查历史验收 | [离线评测](navigation_benchmark/README.md) · [现场验收记录](docs/acceptance/) · [测试策略](docs/design/testing.md) |

`lite2_sim/` 是沿用的目录名，包含当前机载代码。官方 MuJoCo 仿真使用独立工作区。上位机、机载包和测试通过仓库相对路径互相定位；调整目录前可查[工作区结构约定](docs/design/workspace_taxonomy_20261129.md)。

## 开发与验证

在上述虚拟环境中安装测试依赖，可以先验证目录约定、视觉图传和建图配置：

```powershell
.\.venv\Scripts\python.exe -m pip install -r requirements-test.txt
.\.venv\Scripts\python.exe -m pytest -q host_ui/tests/test_paths.py host_ui/tests/test_stream_runtime.py lite2_sim/tests/test_navigation_mapping_pipeline.py
```

全量离线检查入口为 [scripts/test_offline.py](scripts/test_offline.py)。现场应先检查原始深度、TF、地图消息年龄、控制周期和物理急停，再按[实机运动验收流程](docs/subsystems/onboard/S0_REAL_ACCEPTANCE.md)验证运动表现。

[项目许可](LICENSE) · [第三方组件与许可](THIRD_PARTY_NOTICES.md)
