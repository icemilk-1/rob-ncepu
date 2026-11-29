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

## 1.1 部署锚定（提交 4e3773b）

机载部署内容锚定到提交 **4e3773b**（父 3c38840），不以工作树为准——工作树里仍有 CMU/keyframe
未跟踪实现与 TEB 轨道改动。提交内 blob 的 sha256 与机载上传文件逐字节一致：

| 文件 | 提交内 blob sha256（= 机载上传 sha256） |
| --- | --- |
| `octomap_server/src/OctomapServer.cpp` | `c21da24fd801446535b14c67f8f4ecf100232eb5d02023eb4a631db99e2d4406` |
| `octomap_server/include/octomap_server/OctomapServer.h` | `3a433e3225d4630b4d85d3382ee8e1e8a38bdee9f25325ad8667ab31604e248d` |
| `octomap_server/include/octomap_server/ground_band.hpp` | `d4afaae90000092620d17a529a13c6d44b3d338c91a372963a99c6e822595a97` |
| `octomap_server/test/ground_band_test.cpp` | `b4bfe84a305a74da58b2369e15b080c06b79fdc09a9cac716c61ef1589aa7869` |
| `lite2_sim/hardware/navigation_mapping.launch` | `340499c939db9e09d6fedb4f640f74559be24e1fe5146a061d96c72ea0da937b` |

`run_nav_stack.sh` 与上述文件同属 4e3773b，机载版本与提交一致（部署时未改动该文件）。
后续提交 428ca7e 只新增离线测量工具与本文档更新，不参与机载部署。
回滚到本提交并重建即可复现部署；机载备份与步骤见 §2、§4。

**Host UI 启动建图的覆盖层**（2026-11-28 补）：`ssh_ros.py` / `local_ros_stream.py`
现在会在 source jueying 之后再 source 重建的 octomap 覆盖层（候选：`LITE2_OCTOMAP_SETUP`、
`releases/corridor-algorithms-20261121/octomap_ws/devel/setup.bash`），否则从 Host UI
启动建图会解析到 vendor 工作区的旧节点、新判定不生效。该修复随上位机程序生效，无需重启机载。

## 1.2 复核修复部署（提交 aa224c3，当前生效版本）

对抗复核确认的三项隐患在同一工作区修复并部署（`4e3773b` 部署已被本提交取代）：

- 下侧深度上限：`below_ground_tolerance_m=0.18` + `below_tolerance_slope_per_m=0.02`，
  更深的回波判 Ignore，落差/下层地面不再写成自由格。
- 平台二次拟合：首平面下方 0.12–0.50 m 存在足够支撑的水平面时改取低层。
- 拟合失败回退：优先沿用最近 1 s 的有效平面，超时才回退机身相对带。

机载文件与 `git cat-file blob aa224c3:<path>` 逐字节一致：

| 文件 | 提交内 blob sha256（= 机载上传 sha256） |
| --- | --- |
| `octomap_server/src/OctomapServer.cpp` | `405f8d8253b3710e7216a62ebe14a86b7e732573336891b2ca2ba356bd0a91cc` |
| `octomap_server/include/octomap_server/OctomapServer.h` | `29626d21399709eb33d406b4221d07a9772ffe8c8af2f68983d04c270a5d2d7f` |
| `octomap_server/include/octomap_server/ground_band.hpp` | `4ca8f8b37ce6aa1c1413ecc08bba65f370a06a2d85e92961d6cdc6ffb9083135` |
| `octomap_server/test/ground_band_test.cpp` | `21dd86e7002d398396b204a2e582b92bad36e3cd41dba8658388a21ba66a81b9` |
| `lite2_sim/hardware/navigation_mapping.launch` | `88a7c2720c09c289691f98138b5183a0890b86a065607def5895cef045267e64` |

- 重建（必须先 source jueying，见 §5）：`catkin_make --pkg octomap_server --make-args octomap_server_node`；
  `liboctomap_server.so` 含 `below_ground_tolerance`、`lower surface 0.12-0.50 m`、
  `reusing the last valid plane` 三处新字符串。
- 重启：`sudo systemctl restart airace-nav-stack`（机载时钟 00:08:54），新节点 PID 从
  `releases/.../devel/lib/octomap_server/octomap_server_node` 运行。
- 参数回读：`ground_tolerance_m=0.08`、`ground_tolerance_slope_per_m=0.04`、
  `below_ground_tolerance_m=0.18`、`below_tolerance_slope_per_m=0.02`、
  `indoor_ground_rays=true`、`sensor_origin_frame=rslidar`；`/projected_map` 约 3.8 Hz 发布。
- 部署前备份：`/home/ysc/airace_p6_onboard/backup_octomap_ground_band_pre_review_fixes_20261128.tar.gz`。
- 回滚：解包该备份 → 按 §2 重建（带 jueying）→ 重启；或退回提交 `4e3773b` 的源码重建。
- 仓库在 `aa224c3` 之后的提交只含离线测试与文档（平台顶纯测、记录更新），**未部署**；
  机载二进制保持 `aa224c3`，直到下一次统一重启窗口按 §2 重建后再重新锚定。
- 平台二次拟合（低层平面选择）是 PCL 侧逻辑，纯测只能覆盖“平面正确时平台顶判障碍”；
  “贴身 0.2–0.3 m 平台不显示为可通行”需现场摆台或新录包验证。

## 1.3 后续改动（未部署）

2026-11-28 晚新增 `/projected_map` 的 2D 小簇过滤（`projected_speckle_max_cells`，见
[设计说明](../design/ground_relative_occupancy.md#2026-11-28-晚2d-投影小簇过滤projected_speckle_max_cells)）。
该改动位于 `octomap_server` 发布出口，**不在本节部署的 `aa224c3` 二进制内**；现场看到的
`/projected_map` 仍按未过滤口径发布，直到按 deployment-checklist §2026-11-28 投影小簇过滤
重新构建并重启。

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
| “地面相对拟合平面残差—距离”曲线 | **部分：静态包已测，行走包待录** | 见 §7 |

## 7. 地面残差—距离曲线（2026-11-28 首次测量）

工具：[`navigation_benchmark/p5_real_bag/p5_ground_residual_curve.py`](../../navigation_benchmark/p5_real_bag/p5_ground_residual_curve.py)
（纯 Python + `rosbags`，只读包；每帧用 0.8–3 m 地面点拟合平面，按 2° 方位取最低回波，
统计 3/6/9 m 分档的残差，同时报告 `/odom` 速度）。

对旧工作区两份 2026-11-16 实机包（`F:\airace\navigation_benchmark\results\p5_real_calibration\recordings\20261116_204503|204729\passive.bag`）
各取前 200 帧的结果：

| 包 | `/odom` 速度 | 6 m 有符号 p95 | 9 m 有符号 p95 | 9 m 有符号 p50 |
| --- | --- | --- | --- | --- |
| 204729 | **全 0（静止）** | −0.057 m | −0.084 m | −0.138 m |
| 204503 | **全 0（静止）** | +0.039 m | −0.021 m | −0.063 m |

结论：两份包都是**静止标定**录像（`|vx|`、`|wz|` p95 均为 0），只能说明
“站立时地面相对拟合平面几乎不上抬（向上 p95 ≤ 0.04 m），偏差主要是向下（分类上一律判地面）”。
不能用它给 `ground_tolerance_slope_per_m` 定值；行走时的扫描内姿态畸变必须用**直行走包**测。

录制与复测步骤（现场，约 5 分钟直线往返，1 m/s 档）：

```bash
# Xavier
rosbag record -o /home/ysc/straight_walk /filtered_points /rslidar_points /odom /tf /tf_static
# 上位机（有 rosbags 的 Python 环境）
python navigation_benchmark/p5_real_bag/p5_ground_residual_curve.py <bag> 400
```

若行走包在 6–9 m 的**有符号 p95** 明显低于 0.31/0.43 m，可按 TEB 轨道口径把
`ground_tolerance_slope_per_m` 降到 0.02–0.03 再重跑判据 1；未测到行走包前维持 0.04。

## 8. 本次停机部署与静止复核

Xavier 使用 Release 模式编译并启动新的 `octomap_server_node`。可执行文件、构建日志、隔离 ROS 测试与采样文件位于机载 `/home/ysc/airace-nav-fix-3ms7h1tc/`。生产导航、控制台和厂商桥均为 active，控制台根路径返回 HTTP 200。

| 静止采样（12 秒） | 结果 |
| --- | --- |
| 局部分类点云 | 118 帧，P95 帧龄 0.199 s，最大到帧间隔 0.296 s |
| map → base_link TF | 117 次，P95 帧龄 0.100 s，最大 0.105 s |
| /projected_map | 40 帧，477 × 194 格，P95 帧龄 1.634 s |
| 门禁 | 位姿 arm，独立障碍门禁 motion_guard，calibrated=false，armed=false，桥输出为零 |
| 速度档回读 | 沿用现场配置，TEB 为 1.11 m/s、1.28 rad/s。未下发运动目标 |

隔离 ROS master 下，建图节点接收到 2 m 合成校正后，障碍从旧位置消失，并出现在新扫描对应的位置。独立假动作服务器上，两个相继抢占的目标分别收到带其自身目标 ID 的速度帧。上述测试均未连接厂商运动通道。

现场反馈机体长宽为 60 × 30 cm。运动继续锁定，仍待测量各边相对 base_link 的偏移、制动性能及障碍观测覆盖。窄门行进、真实回环和运动中点云时效仍待现场验收。
