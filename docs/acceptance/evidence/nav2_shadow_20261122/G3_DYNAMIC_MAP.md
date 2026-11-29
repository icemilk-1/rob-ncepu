# G3 动态物体残留只读核查（2026-11-22）

## 1) 动态叠加层是否开启

- 机载运行命令（`pgrep`）：
  `roslaunch --wait .../navigation_mapping.launch start_lidar_driver:=true enable_self_filter:=true`
  **未传 `enable_dynamic_map_layer:=true`** → 使用 launch 默认值 **false**。
- `navigation_mapping.launch:56-57`：`enable_dynamic_map_layer` 默认 false；false 时 `/host_ui/map_topic=/projected_map`，true 时切到 `/p5_dynamic_map`。
- ROS 只读检查：`rosparam get /host_ui/map_topic` = `/projected_map`；`rostopic list` 无 `/p5_dynamic_map`；`rostopic info /p5_dynamic_map` 返回 Unknown topic。
- Host `/api/status`：`map.describe.name=map`、`327x473 @0.05`、`origin=(-9.9,-12.5)`、`map_identity=projected_map`、`content_revision=0`；`map_health.valid=true`、`age_s=2.40`。

**结论**：当前为**仅 octomap（`/projected_map`）**，没有独立的动态层/时间衰减层。动态物体是否清除取决于 octomap 的射线清除与 log-odds 更新，而不是动态层。

## 2) TF / 点云时间域抽样（只读）

- `/rslidar_points_self_filtered`：stamp age **0.038 s**。
- `/projected_map`：stamp age **2.483 s**（地图约 1 Hz）。
- `/tf`：last age **0.519 s**；stamp 序列正常。

主机侧时间域一致；此前实时容器里出现的 `Message Filter dropping ... earlier than all the data in the transform cache` 是否仍存在，需要在**容器内 nav2.log** 里确认（最新 live 影子通过，日志未导出）。下一步把 `nav2.log` 复制到 `/field/export` 后再跑一次 live 影子。

## 3) A/B 临时障碍（待现场执行）

- 方案：操作员在前方可见区域放一个临时障碍并保持，回“放好”；只读采样 `/projected_map` 15 s（2 Hz，统计占据格/未知格与近场区域占据数）；移走障碍，回“移走”；继续采样 15 s。
- 判定：移走后占据格在 **1–2 s（1–2 个地图周期）** 内回到基线；记录残留格数与清除时间。若长时间不清，说明仅 octomap 时动态残留确实存在，需要开动态层或调整清除策略。
- 全程 REST/rostopic 只读，不连 WS、不运动；机器人当前趴姿/未使能。

## 等级

- 第 1/2 项：VERIFIED（只读，真机在线）。
- 第 3 项：待现场操作员配合；未执行前不写结论。
- 动态层未开启这一点是**当前事实**，不是缺陷结论；是否开启由现场决定。

## 操作员决定（2026-11-22）

- 动态过期格**落 unknown**，保留 `allow_unknown=true`（选项 2）。
- **动态层只做观测，不作为运动地图源**；运动侧继续 C 方案：静态 `/projected_map` + 局部 `obstacle_layer` 新鲜点云、低速、物理急停。
- 已知风险（记录在案）：`_expired` 格落 unknown 且 `allow_unknown=true` 时，规划可能把已过期区域当作可通行；由于动态层不接运动地图，风险目前限定在观测/影子；接入运动地图前必须重新评估，不能默认沿用。
- `shadow_params.yaml` 已将 `vx_max/wz_max` 调到 3.0（0–3 上限政策）；探针硬界（0..0.301 / ±0.651）需在下一轮部署时同步改为 3.0，否则会误判 OUT-OF-BOUNDS；实际运动档位仍按 ≤0.3 m/s。