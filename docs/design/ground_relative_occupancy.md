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
2. 平面外再放宽带：`ground_tolerance_m + ground_tolerance_slope_per_m × 分段折算距离`。
   平面对**刚性**倾角（安装角、地图倾斜）已经能完全吸收；剩下的是扫描内俯仰变化造成的
   随距离增长的残差，因此采用分段带宽。默认在 2 m 处为 0.107 m、6 m 处为 0.16 m，随后线性过渡到 9 m 处的 0.44 m。9 m 以外采用 0.08 + 0.04 × 距离。
3. 纯几何实现放在 `octomap_server/include/octomap_server/ground_band.hpp`，
   离线单测 `test/ground_band_test.cpp`（g++ 直接编译，无 ROS/PCL 依赖）覆盖：
   平地、刚性 2.5° 倾斜、扫描内俯仰波动的“波纹地面”、近处 0.25 m 低箱、9.3 m 处 2 m 墙、
   头顶结构、非有限点、参数校验；并保留“固定 3 cm 带宽会把远端地面环判成障碍”的回归对照。

## 参数（octomap_server 私有命名空间）

| 参数 | 默认 | 含义 |
| --- | --- | --- |
| `ground_tolerance_m` | 0.08 | 零距离处的带宽半宽（上侧） |
| `ground_tolerance_slope_per_m` | 0.04 | 每米水平距离的放宽量（上侧） |
| `below_ground_tolerance_m` | 0.18 | 零距离处下侧仍算地面的深度 |
| `below_tolerance_slope_per_m` | 0.02 | 下侧深度随距离的放宽量（覆盖实测向下残差 9 m p50 −0.14 m） |
| `pointcloud_min_z/max_z` | 0.15 / 1.5 | `indoor_ground` 档只把 max_z 当作障碍高度上限；min_z 仅在“无有效平面且无最近平面”的最后回退中使用 |
| `occupancy_profile` | `indoor_ground` | `baseline` 可回退旧行为（绝对 map Z） |

## 边界与已知取舍

- 远处“整体低而平”的物体（如 9 m 外 <0.44 m 的矮台）会被并进地面；近处（2–3 m）仍按 0.1–0.2 m
  分辨。障碍柱面只要有任意高度超过带宽即会占据该格，墙不受影响。
- 已经写进地图的旧残影不会因本改动消失：需要重启建图（新树）或等待走近后由自由射线清除。
- 平面拟合失效（点数不足、剧烈坡面）时先沿用最近 1 s 内的有效平面；超过 1 s 才回退到
  机身相对带（该带仍有同样的问题，出现相应日志时要按现场处理）。
- 主 OctoMap 比较扫描时刻的 map→odom 与本轮建图起点。平移达到 0.50 m 或旋转达到约 10° 时，先将旧投影置为未知，清空树、命中时间与地面缓存，再从新扫描建图。未重新观测的区域保持未知。
- 仍在用绝对 z 窗口的可选节点：`p5_dynamic_map_layer`（默认关闭）与
  `online_keyframe_rebuild_node`（默认关闭）仍按 `pointcloud_min_z=0.15 / max_z=1.5`
  的 map 系窗口取点；启用它们之前要按本文件的同一口径改造，否则会把远端地面环带回来。

## 2026-11-28 对抗复核发现与处理

多智能体复核确认了以下问题，处理状态如下（均已在 2026-11-28 停机部署批次修复或记录）：

- **平台被当成地面**（已修复）：拟合后再对“低于首平面 0.12–0.50 m”的点做一次 RANSAC，
  若存在足够支撑的水平面（≥100 内点、跨度与偏移合法）则改取低层平面。机器人站在平台上时
  低层不可见，仍取平台，语义正确。
- **下侧无界**（已修复）：新增 `below_ground_tolerance_m + below_tolerance_slope_per_m·r`
  下侧深度上限；更深的回波判 Ignore（不产生自由射线/端点），0.1–0.5 m 落差不再被写成自由格。
  上限覆盖实测向下残差（9 m p50 −0.14 m）。
- **拟合失败回退**（已修复）：优先生效最近 1 s 内的有效平面，超时才用机身系固定带；
  相应告警为 `reusing the last valid plane` / `using conservative body-height band`。
- **Host UI 启动建图**（已修复，f3a990c）：ssh 流在 jueying 后再 source 重建覆盖层，
  避免解析到 vendor 工作区旧节点；`test_transport_overlay.py` 守护。
- **低障碍 3–6 m 并进地面**（按 TEB 轨道修订后的包络口径接受）：0.2 m 自约 3 m、0.3 m 自约
  5.5 m 起判地面；注意地面端点会写 free，会主动清除先前标过的该类占据。近距（≤3 m）由
  2D 地图保留、3 m 外由局部 STVL 层兜底。

## 2026-11-28 晚：2D 投影小簇过滤（`projected_speckle_max_cells`）

现场症状：走廊里两把椅子之间没有东西，`/projected_map` 上却有几小撮占据格，规划因此把缝判死。
`/projected_map` 是八叉树的柱状投影：任意一个杂波体素都会把对应的 2D 格标成 100；再经
`nav.inflate_m≈0.45`（当时的仓库默认；**2026-11-29 起默认改为 0.30**，一条杂波点对应封死约 0.6 m 宽而
非 0.9 m，缝仍会被判死）的单格膨胀，每个杂波点都相当于封死约 0.9 m 宽的一条带，椅子缝就是这样被
"看不见的东西"堵住的。

- 实现：`octomap_server` 发布 `/projected_map` 时对**副本**做 8 连通分量过滤，占据分量
  ≤ `projected_speckle_max_cells` 格时发布为自由(0)，其它结构（椅子座面/背、墙、箱体）不动。
  内部 `m_gridmap` 保留八叉树的全部叶子——同一处如果继续累积证据长成大簇，下一次发布即以占据
  形态出现，不会被永久抹掉。纯几何实现见
  `ros1_ws/.../octomap_server/include/octomap_server/projected_speckle.hpp`，单测
  `test/projected_speckle_test.cpp`（g++ 直接编译，无 ROS/PCL 依赖）。
- 语义：写 0（已知自由）而不是 -1（未知），因为 `allow_unknown=false`（GlobalPlanner 与
  runtime 预览规划都按此口径）会把未知当障碍；只有自由才能真的让出通道。
- 默认与调参：launch 默认 0 格，保留椅腿等小占据簇，可经
  `LITE2_PROJECTED_SPECKLE_MAX_CELLS` 覆盖；0 = 关闭。**必须保持个位数**：0.15 m 体素预滤波后
  椅腿一类的真实细障碍同样只有几格，这层只是噪声过滤，不能替代障碍门禁与 TEB `min_obstacle_dist`。
- 失效边界：滤波只发生在发布出口，不影响八叉树、TTL、置信度锁与自由射线清除；也不清除
  **多格**的旧残影（地面环弧段、被搬走的物体拖影）——那类残影要靠新树或走近后的自由射线清除。
- Host UI 显示同步变化：被过滤的格子在画布上显示为自由色，与实际规划口径一致。

### 证据等级

| 项 | 等级 | 说明 |
| --- | --- | --- |
| 2D 小簇过滤几何与回归 | OFFLINE-ONLY | WSL g++ 11 编译 `projected_speckle_test` 全绿；合成栅格 |
| launch/参数接线与发布路径契约 | OFFLINE-ONLY | `lite2_sim/tests/test_navigation_mapping_pipeline.py` |
| 重建 `octomap_server` 并在 Xavier 部署 | UNVERIFIED | 未编译、未部署；部署前仍运行 aa224c3 二进制 |
| 椅子缝实机通过 | NEEDS-HW | 需部署后现场复测 |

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
