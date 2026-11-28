# 地面相对占据：远端地面不再被判为障碍

2026-11-28。解决的症状：`/projected_map` 上地面铺满障碍散点，上位机点选与 TEB 全局代价地图
因此把空地判成 blocked。

## 机制（代码依据）

- 链路：`/rslidar_points` → 预滤波（0.15 m 体素 + RADIUS）→ `/filtered_points` →
  `octomap_server` 在 map 系插入 → `/projected_map`（上位机地图与 TEB static_layer）。
- baseline 档按**绝对 map 高度**判定障碍：`pointcloud_min_z=0.15 / max_z=1.5`。地面在 map 约
  −0.37 m，因此障碍带是地面上方约 0.52–1.87 m。
- 单帧内的地面回波只有约 7 个“环”（16 线雷达在 0.487 m 安装高下，−15°…−3° 对应 1.9–9.3 m），
  环与环之间没有地面点。行走时机身俯仰在 100 ms 扫描周期内变化，落点高度误差随距离线性增长
  （9 m 处 2.5° 约 0.4 m）。只要地图系与拟合地面的俯仰差达到约 2.5°，9 m 外的地面环就跨过
  0.15 m 落入障碍带。
- 放大机制：`sensor_model_hit=0.7` 单次命中即占据；`filter_speckles=false`；TTL 只衰减
  8 m 内弱命中，远处残影永不过期。于是每次经过都把一圈“地面环”烙进地图。

## 修复（本仓库当前实现）

1. `occupancy_profile` 默认改为 `indoor_ground`（launch 与 `run_nav_stack.sh` 一致）。
   该档每帧从 0.8–3 m 的地面点拟合地面平面，按“高出平面”分类，而不是绝对 map Z；
   地面点只用于自由射线清空，从不写成占据叶子。
2. 平面外再放宽带：`ground_tolerance_m + ground_tolerance_slope_per_m × 水平距离`。
   平面对**刚性**倾角（安装角、地图倾斜）已经能完全吸收；剩下的是扫描内俯仰变化造成的
   随距离增长的残差，所以容差随距离线性放宽。默认 0.08 m + 0.04 m/m：
   2 m 处 0.16 m（近处低障碍仍拦）、9 m 处 0.44 m（远端地面环全判为地面）。
3. 纯几何实现放在 `octomap_server/include/octomap_server/ground_band.hpp`，
   离线单测 `test/ground_band_test.cpp`（g++ 直接编译，无 ROS/PCL 依赖）覆盖：
   平地、刚性 2.5° 倾斜、扫描内俯仰波动的“波纹地面”、近处 0.25 m 低箱、9.3 m 处 2 m 墙、
   头顶结构、非有限点、参数校验；并保留“固定 3 cm 带宽会把远端地面环判成障碍”的回归对照。

## 参数（octomap_server 私有命名空间）

| 参数 | 默认 | 含义 |
| --- | --- | --- |
| `ground_tolerance_m` | 0.08 | 零距离处的带宽半宽 |
| `ground_tolerance_slope_per_m` | 0.04 | 每米水平距离的放宽量 |
| `pointcloud_min_z/max_z` | 0.15 / 1.5 | `indoor_ground` 档只把 max_z 当作障碍高度上限；min_z 仅用于平面失效时的保守回退 |
| `occupancy_profile` | `indoor_ground` | `baseline` 可回退旧行为（绝对 map Z） |

## 边界与已知取舍

- 远处“整体低而平”的物体（如 9 m 外 <0.44 m 的矮台）会被并进地面；近处（2–3 m）仍按 0.1–0.2 m
  分辨。障碍柱面只要有任意高度超过带宽即会占据该格，墙不受影响。
- 已经写进地图的旧残影不会因本改动消失：需要重启建图（新树）或等待走近后由自由射线清除。
- 平面拟合失效（点数不足、剧烈坡面）时回退到机身相对带——这条路径仍会重现有同样的问题，
  只是罕见；出现 `Indoor floor fit unavailable` 日志时要按现场处理。
- 地图校正（map→odom 跳变）不会重建已有叶子，`navigation_height` 节点对此有独立的
  `global_correction_requires_tree_rebuild` 保护。
- 仍在用绝对 z 窗口的可选节点：`p5_dynamic_map_layer`（默认关闭）与
  `online_keyframe_rebuild_node`（默认关闭）仍按 `pointcloud_min_z=0.15 / max_z=1.5`
  的 map 系窗口取点；启用它们之前要按本文件的同一口径改造，否则会把远端地面环带回来。

## 2026-11-28 对抗复核发现（未处理项）

多智能体复核确认、尚未修复的风险（均需重建 `octomap_server` 后才会改变，部署时一并处理）：

- **平台被当成地面**：地面拟合候选窗口 `level.z ∈ [-0.70,-0.08]` 与平面偏移
  `v3/v2 ∈ [0.08,0.70]` 可能让“贴着机器人的 0.2–0.29 m 大平台顶面”赢得 RANSAC，
  平台顶与其下方真地面都被判 ground，平台在 2D 图上变成可通行。旧实现用
  `m_indoorFloorZ ± 0.10` 固定地面高度排除了这类面；放宽窗口是为适应姿态变化，
  但去掉了这道保护。建议：拟合后再对“低于首平面 0.12–0.5 m”的点做一次 RANSAC，
  若存在足够的低层水平面则以低层平面为准（机器人站在平台上时低层不可见，仍取平台）。
- **下侧无界**：`classify_point` 只约束上侧，低于平面任意深度的回波都判 ground，
  且 `indoor_ground_rays` 会把端点写成 free；0.1–0.5 m 的落差/下层地面会被投影成自由格
  （baseline 时代这些点根本不入图，TEB 把 unknown 视为 blocked）。建议给下侧加深度上限
  （超出判 Ignore），上限需小于现场关心的落差高度、大于实测向下残差（9 m 处 p50 −0.14 m）。
- **拟合失败回退**：平面拟合无效时仍用机身系固定 0.15–1.5 m 带判障碍且不产生 ground；
  俯仰下远端地面会重新入障、低于 0.58 m 的障碍全部丢失。建议回退改为“沿用最近一次有效平面
  （短时窗）+ 无地面时的保守策略”，而不是固定带。
- **Host UI 启动建图**（已修复）：ssh 流只 source jueying，会用 vendor 工作区的旧节点，
  新判定不生效。已在 `ssh_ros.py` / `local_ros_stream.py` 增加重建覆盖层 source，
  并有单测守护。

## 证据等级

| 项 | 等级 | 说明 |
| --- | --- | --- |
| 几何分类与回归对照 | OFFLINE-ONLY | WSL g++ 11.4 编译 `ground_band_test` 全绿；合成扫描，非实机 |
| launch/参数接线契约 | OFFLINE-ONLY | `lite2_sim/tests/test_navigation_mapping_pipeline.py` |
| vendored octomap_server 重建与部署 | UNVERIFIED | 本改动未在 Xavier 上编译、未部署 |
| 实机地图不再出现地面环 | NEEDS-HW | 需重建并部署后现场跑图确认 |

## 现场验证步骤

1. Xavier 上重建 `octomap_server`（`catkin_make` 或既有部署脚本），确认 `ground_tolerance_m`
   参数被节点读入（`rosparam get /octomap_server/ground_tolerance_m`）。
2. 重启建图（必须新树），低速走一段包含已知墙/箱与空地的路径。
3. 保存上位机地图。预期：地面无环形散点；已知墙体、≥0.4 m 箱体仍为障碍；起点可通行。
4. 若远处仍有地面残点，先按 0.05→0.06 提高 `ground_tolerance_slope_per_m` 再试；
   若远处矮障碍漏判，则下调。每次调整都要记录参数与截图。
5. 回退：`occupancy_profile:=baseline`（旧行为）或把 slope 设为 0、`ground_tolerance_m` 设回 0.03。
