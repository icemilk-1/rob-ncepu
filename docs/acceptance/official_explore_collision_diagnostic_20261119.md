# 官方场地探索碰撞专项诊断

日期：2026-11-19　工作区：`F:\airace_clean`　起始 Git 基线：`969a969f9ab700cf2c04765b7f08a7fae60d09a0`

## 结论

基线 `--explore` 在仿真时间 `55.35s` 发生一次 `unsupported_step_or_slope`。机器人以约 `0.15m/s` 前进到官方场地的陡坡边缘；执行器支撑探测得到局部坡度约 `77.1°`，超过配置的 `15°` 上限。碰撞记录中的 `geometry=null`，身体包络没有与障碍几何发生碰撞。更早的代价地图已测得计划方向相邻单元坡度 `34–37°`，但 `terrain_hazard=false`，局部采样将前进候选当作可行。根因是地形投影把贴近当前高度的陡面落差归作地面，地形栅格又只阻挡高于支撑面的凸起；已计算的坡度没有进入可通行判定。

在地形图中拒绝超过既定坡度门限的实测单元，并保留陡面回波后，固定 seed 42 连续五次官方探索均为零碰撞。每次机器人都实际行驶 `3.621m`、融合 `504` 次扫描、访问一个前沿；终态是“无可达前沿”对应的 `map_complete`。按官方场地 `x=[0,12]、y=[0,10]m` 包围框统计的已知空闲覆盖率为 `16.21%`。这不是全场覆盖验收；覆盖率低于碰撞基线的 `34.80%`，报告保留此功能退化，不把提前停止说成覆盖成功。

## 碰撞时刻和前后 5 秒证据

基线 run：`lite2_sim/runs/mujoco_20261118_223452_be1143`。碰撞前沿目标为 `(2.525, 7.525)m`，最后的局部目标约为 `(2.225, 8.175)m`。

| 量 | 观测值 |
|---|---:|
| 事件仿真时间 | `55.35s` |
| 候选机身位置与朝向 | `(1.8043, 8.2081)m, yaw=0.0292rad` |
| 保留位置 | `(1.7968, 8.2079)m, yaw=0.0322rad` |
| 支撑高度变化 | `0.4500 → 0.4406m`，下降约 `9.4mm`，小于 `0.12m` 台阶上限 |
| 支撑面法线与坡度 | `(0.974, -0.037, 0.223)`，约 `77.1°`，高于 `15°` 门限 |
| 执行器碰撞分类 | `unsupported_step_or_slope`，`geometry=null` |
| 事件时定位误差 | map 估计与真值平移差约 `0.035m`，航向差约 `0.0011rad` |
| 前 5 秒平均线速度 | 指令 `0.1402m/s`，实际 `0.1384m/s` |
| 前 5 秒平均角速度 | 指令 `-0.2057rad/s`，实际 `-0.2035rad/s` |
| 最后控制 tick | 指令 `(0.15, -0.4)`；之后执行器因支撑拒绝将速度清零 |
| 前 5 秒最小机身包络净空 | `0.100m`，对场地 group-3 几何逐帧复算 |

在碰撞位置所在的 `5cm` 地图单元，地形高度约 `0.444m`、坡度约 `0.42°`、`terrain_hazard=false`；相邻下坡单元高度约 `0.341m`、坡度约 `34.5°`，仍未被标作 hazard。同期局部 rollout 记录 `25` 个速度候选中仅 `1` 个有效，地形、支撑、占据和未知区拒绝数均为 `0`。这与执行器最终检测到陡坡相互印证：传感器投影和地形栅格漏掉了下坡边缘，局部控制器因此放行。

速度指令与执行速度在该窗口内接近，map 定位误差也远小于 `0.26m` 规划余量。证据不支持把根因归到控制跟踪、定位漂移或命令时延。此仿真没有 ROS TF 树，记录的是 map/odom 估计与 MuJoCo 真值，因而不能据此评价真机 TF 时效。近障回波在碰撞前持续存在；当前证据没有证明雷达盲区是主因。碰撞触发属于执行器的支撑坡度门禁，而上游故障是坡度代价图漏放行，不是机身 footprint 与几何体相交。

## 与 `--navigate` 的对照

`--navigate` 基线 run `lite2_sim/runs/mujoco_20261118_223444_fdc51e` 从 `(1,1)m` 到 `(1.5,1)m`，终点误差 `0.0957m`、零碰撞；修复后复验 run `lite2_sim/runs/mujoco_20261119_102323_fa295a` 误差 `0.0884m`、零碰撞。两者都用同一 `NavigationSession`、A* 路径、`local_sampling` 控制器、footprint 检查和 MuJoCo 速度执行器。区别是导航使用固定坐标目标，探索动态选择 frontier 并反复更新目标；探索目标路线会进入未被坡度代价层阻挡的陡坡边缘，固定的近距离导航目标不会经过该区域。因此成功导航不能证明探索坡地安全。

## 局部修复

改动限于共享仿真地形处理和两个针对性回归：

- 在 [terrain.py](/F:/airace_clean/lite2_sim/controllers/sensor_capture/navigation_core/terrain.py:55) 中，具有可靠陡峭法线且高度接近地面的回波不再作为地面；它们以内部陡边证据进入局部地形 hazard。
- 对高度图计算出的坡度超过配置 `max_slope_deg` 的新鲜单元设置 hazard，并禁止连续地面清理重新放行这些单元。未改变门限 `15°`、机器人 footprint 或导航接口。
- 在 [test_navigation_session.py](/F:/airace_clean/lite2_sim/tests/test_navigation_session.py:267) 增加贴地陡面分类和超限坡度阻挡回归。

没有修改 ROS 包名、话题、TF 契约、SDK 控制或真机权限；本次所有运动均为官方场地 MuJoCo 模拟。

## 指标

| 模式/阶段 | 碰撞 | 结果 | 仿真时间 | 路程 | 官方场地包围框空闲覆盖率 | 最小包络净空 |
|---|---:|---|---:|---:|---:|---:|
| 修复前 `--explore`，seed 42 | 1 | collision | 56.4s | 7.916m | 34.80% | 全程采样 `0.044m`；碰撞前 5 秒 `0.100m` |
| 修复后 `--explore`，seed 42，5 次 | 0/5 | 5 次均无可达前沿终止 | 每次 50.4s | 每次 3.621m | 每次 16.21% | 每次全场采样 `0.100m` |
| 修复前 `--navigate` | 0 | goal_reached | 6.05s | 0.407m | 不适用 | `0.100m` |
| 修复后 `--navigate` 复验 | 0 | goal_reached | 6.05s | 0.407m | 不适用 | `0.100m` |

覆盖率分母是官方场地 `12×10m` 包围框内的 `48,000` 个 `5cm` 栅格；对照 `navigation_verification.json` 全图覆盖比 `3.59%` 会低估场地内覆盖，因为规划栅格范围为 `26×22m`。五次复跑使用相同 seed 42，证明固定场景的重复性，不代表随机布局或传感器噪声鲁棒性。

## 回归结果

- 官方专用核心回归：`185` 项，`0` 失败，`96` 跳过；跳过项来自官方专用迁移排除清单。日志：`official_explore_core_regression_20261119.log`。
- 新增地形测试：`2/2` 通过。日志：`official_explore_terrain_regression_20261119.log`。
- 导航、探索与障碍守卫定向回归：`173/173` 通过。日志：`official_explore_host_nav_regression_20261119.log`。
- 机载、搜救与 ROS ingress：`75` 通过、`1` 跳过。日志：`official_explore_onboard_vision_regression_20261119.log`。
- P6-VISION 公开 RGB 离线回放：检测器已执行，`15/15` 检查通过；深度和 TF 为合成输入。结果：`official_explore_public_rgb_vision_replay_20261119.json`。
- 完整 Host UI pytest：`755` 通过、`3` 失败。两项失败依赖 clean 迁移中未保留的历史 telemetry 文件；另有一项 WebSocket 测试期望 `hello`、收到 `state`。这三项不触及本次地形模块；完整日志保存在 `official_explore_full_host_pytest_20261119.log`。

各仿真原始轨迹、命令、地图和 collision JSON 位于对应 run 目录；汇总数据在 [official_explore_collision_diagnostic_metrics_20261119.json](/F:/airace_clean/docs/acceptance/official_explore_collision_diagnostic_metrics_20261119.json)。完整 Host UI pytest 的三个既存/迁移环境失败没有计入上述通过的定向导航、机载和视觉回归。
