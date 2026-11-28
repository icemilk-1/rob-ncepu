# 地面相对占据部署记录（2026-11-28）

对应改动：障碍判定从“绝对 map 高度窗口”改为“每帧拟合地面平面 + 随距离线性放宽的地面带”。
设计说明见 [docs/design/ground_relative_occupancy.md](../design/ground_relative_occupancy.md)。

## 1. 部署内容与位置

| 文件 | 机载路径 | 说明 |
| --- | --- | --- |
| `ground_band.hpp`（新增） | `releases/corridor-algorithms-20261121/octomap_ws/src/octomap_server/include/octomap_server/` | 纯几何分类逻辑 |
| `OctomapServer.cpp/.h` | 同上（`src/`、`include/octomap_server/`） | `splitIndoorGround` 接线 + 两个新参数 |
| `ground_band_test.cpp`（新增） | 同上（`test/`） | C++11 离线单测 |
| `navigation_mapping.launch` | `source/lite2_sim/hardware/` | 默认档 `indoor_ground` + `ground_tolerance_m` / `ground_tolerance_slope_per_m` |
| 同一套 octomap 文件 | `source/ros1_ws/src/vendor/Lite3_SLAM/octomap_mapping/octomap_server/` | 部署源码树同步，避免下次从 source 重建时回退 |

上传后逐文件 sha256 比对一致（cpp `c21da24f…`、h `3a433e32…`、hpp `d4afaae9…`、launch `340499c9…`）。

## 2. 重建

```bash
source /opt/ros/melodic/setup.bash
source /home/ysc/jueying_mapping_localization_ws/devel/setup.bash   # 必须，见 §5
cd /home/ysc/airace_p6_onboard/releases/corridor-algorithms-20261121/octomap_ws
catkin_make --pkg octomap_server --make-args octomap_server_node
```

- 只构建 `octomap_server_node` 目标：包内旧目标 `MyOctomap` 缺 `<chrono>`，完整 `all` 会失败，
  与本次改动无关，未修改该文件。
- 产物 `devel/lib/liboctomap_server.so` 更新时间 00:23（机载时钟 2018-01-29），
  `strings` 校验含 `ground_tolerance` 与 `Invalid ground band (%s); using conservative body-height band`。

## 3. 重启与运行验证（VERIFIED，机载在线）

- `sudo systemctl restart airace-nav-stack`（机载时钟 00:34:02）。`airace-web-console` 为
  `BindsTo=airace-nav-stack.service`，重启期间上位机断线重连、操控租约 3 s 超时、探索取消属预期副作用。
- 新 `octomap_server_node` 运行于 `releases/corridor-algorithms-20261121/octomap_ws/devel/lib/octomap_server/`。
- 参数回读：`ground_tolerance_m=0.08`、`ground_tolerance_slope_per_m=0.04`、
  `indoor_ground_rays=true`、`sensor_origin_frame=rslidar`、`occupancy_min_z=-1.0`。
- 数据面：`/filtered_points` ≈4.9 Hz 进图；`/projected_map` ≈1.4 Hz，448×201 @0.05 m；
  `map→rslidar` TF 正常；`hdl_graph_slam` / `prefiltering` / `scan_matching_odometry` 均在运行。

## 4. 回滚

- 部署前备份：`/home/ysc/airace_p6_onboard/backup_octomap_ground_band_pre_20261128.tar.gz`
  （含两个工作区的 octomap 源、旧 `octomap_server_node` 二进制、旧 launch）。
- 回滚步骤：解包覆盖 → 按 §2 重建（必须带 jueying 环境）→ `sudo systemctl restart airace-nav-stack`。
- 仅回退判定档、不重建二进制：`occupancy_profile:=baseline`（旧绝对高度窗口，远端地面问题会回来）。
- 地图残影：重启即新 octree；不重启则旧叶子保留。

## 5. 重建前置条件（必读）

**重建 corridor 工作区前必须先 source jueying 工作区**。2026-11-28 部署实测：在只 source
`/opt/ros/melodic` 的环境下运行 `catkin_make`，catkin 会重新生成该工作区的 `devel/setup.*`，
其中 `ROS_PACKAGE_PATH` 只剩 `corridor_ws/src:/opt/ros/melodic/share`；建图栈重启后
`$(find rslidar_pointcloud)` 解析失败，`navigation_mapping.launch` 启动即退
（`Resource not found: rslidar_pointcloud`），建图全停。

验证方法：`bash -c 'source <ws>/devel/setup.bash; echo $ROS_PACKAGE_PATH'` 应包含
`corridor_ws/src`、`jueying_mapping_localization_ws/src`、`/opt/ros/melodic/share` 三段。

## 6. 证据等级

| 项 | 等级 | 依据 |
| --- | --- | --- |
| 二进制重建、参数回读、地图发布 | **VERIFIED**（机载在线） | 本记录 §2–§3 |
| 离线几何单测与 launch 契约 | **OFFLINE-ONLY** | WSL g++ C++11 单测；53 项定向 pytest |
| 远端地面散点消失 | **NEEDS-HW**（走查待做） | 需现场直行/探索后保存地图核对 |
| “地面相对拟合平面残差—距离”曲线（p50/p95） | **待回放数据** | TEB 轨道要求；用于回填 slope |
