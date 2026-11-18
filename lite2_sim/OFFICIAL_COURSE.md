# 官方场地接入

官方资源包位于工作区的 `resources/training-package-v8/`，场景配置通过 `official_scene_mjb` 指向其中的物理场景。

从工作区根目录执行以下命令。

```powershell
& ./lite2_sim/.venv-mujoco/Scripts/python.exe ./lite2_sim/run_mujoco.py --scene official_course --check --headless
& ./lite2_sim/.venv-mujoco/Scripts/python.exe ./lite2_sim/run_mujoco.py --scene official_course --navigate --headless --goal-x 1.5 --goal-y 1
& ./lite2_sim/.venv-mujoco/Scripts/python.exe ./lite2_sim/run_mujoco.py --scene official_course --explore --headless
```

去掉 `--headless` 可查看窗口。配置位于 `config/official_course.json`，初始位置为 `(1, 1, 0.33)` 米。目标坐标采用官方场地物理坐标。旧参考场地通过 `--scene ruins_reference` 运行。

导入器读取官方 `competition-course.mjb`，排除有关节自由度的机器人子树，导入 772 个静态几何体。网格使用编译模型中的顶点与面，位姿采用世界坐标，同时导入碰撞掩码、摩擦参数与几何颜色。材质纹理和接触求解参数采用现有场景设置。组合后的物理参数属于本项目适配配置。

机器人使用现有厂商 Lite2 URDF，带 RGB、深度、理想雷达和 IMU 接口。导航沿用速度响应与位姿夹具模型，可用于地图、规划和避障算法研究。关节姿态由位置伺服保持，腿部动力学行走、步态与真实越障能力需要独立控制器验证。

官方场地没有配置本项目的课程检查点，使用点目标导航或自主探索入口。目标需选在适合 Lite2 通行的区域。

2026-11-16 首轮验证中，场景静态几何、模型及传感器检查通过。从 `(1, 1)` 到 `(1.5, 1)` 的速度级导航报告到达，目标误差约 0.096 米，碰撞计数 0。首轮使用 0.445 米初始高度，随后改为现有 Lite2 的 0.33 米高度，复验通过，目标误差约 0.096 米，碰撞计数 0。最终记录位于 runs/mujoco_20261116_170814_becb96。

输出目录包含组合场景 XML、模型清单、传感器图像、地图、轨迹和导航报告。模型清单保存官方 MJB 的 SHA-256。
