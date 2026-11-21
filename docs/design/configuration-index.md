# 跨模块配置索引

**规范配置保留在各包内**（以维持 `$(find lite2_sim)` 与相对路径引用不破坏）。本文件仅作索引与参数说明，不存放会破坏引用的副本。

## 仿真（MuJoCo 官方场地，位于独立仿真工作区）

自 2026-11-18 起，官方仿真已迁至 [F:/airace_projects/simulation](F:/airace_projects/simulation/README.md)。以下仿真专用配置位于该工作区的 `lite2_sim/config/` 下；**本仓库不再包含** `official_course.json`、`randomization/`、`depth_camera_sim.json`、`lite2_velocity_adapter.json`。

- `official_course.json` — 官方场地场景。起点 (1,1,0.33) m；`official_scene_mjb` 指向官方 `competition-course.mjb`；相机/雷达为仿真假设（`mount_status=assumed_pending_physical_calibration`，雷达 `model_status=ideal_simulated_..._not_selected`）。`mujoco_navigation` 块覆盖导航参数；`navigation.goal_xy_m` 提供默认目标。
- `unified_frontier_v1.json` — 统一前沿探索参数；本工作区 `lite2_sim/config/unified_frontier_v1.json` 与仿真工作区各有一份。
- `randomization/{ideal,sim2real_v1,sim2real_aggressive}.json` — 随机化剖面（区间/定值，采样与审计由 `navigation_core/randomization.py` 完成，仅仿真工作区）。
- `lite2_velocity_adapter.json` — 速度级执行适配（仿真假设，实机响应待实测，仅仿真工作区）。
- `depth_camera_sim.json` — 深度相机仿真配置（仅仿真工作区）。

## 机载 / 上位机
- `host_ui/config.json` — **`onboard_navigation.launch` 默认引用**（`$(find lite2_sim)/../host_ui/config.json`）。键：`schema_version, link, limits, safety, posture, nav, explore, map, web, record`。`link` 含机器人连接参数；`limits/safety` 为速度与安全门禁。
- `host_ui/config.example.json` — 配置模板。
- `lite2_sim/hardware/profile.example.json` — 机载运行剖面示例。

## 关键导航默认值（仿真）
- 物理 2 ms，导航 20 Hz，雷达 10 Hz，全局重规划 2 Hz。
- 前进上限 0.15 m/s，转向 0.4 rad/s，指令有效期 0.30 s。
- 栅格 0.05 m，全局规划半径 0.28 m，优选净空 0.16 m；机身 0.60×0.44 m，软余量 0.64×0.48 m。
- 坡度上限 15°，高度突变上限 0.08 m。

> 实机速度/安全参数以 `host_ui/config.json` 的 `limits/safety` 与现场授权为准；仿真参数不得直接当作实机验收依据。
