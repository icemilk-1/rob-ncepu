# CMU 隧道导航轨（备选后端，未部署）

- 日期：2026-11-29
- 位置：工作树 `refactor/layout-20261121`，**未提交、未部署**（机载部署锚定仍是提交 4e3773b，见
  [地面带部署记录](../../acceptance/ground_band_deploy_20261128.md) 的 §1.1）
- 状态：契约与启动器离线通过（OFFLINE-ONLY）；catkin 编译与真机运行 **UNVERIFIED / NEEDS-HW**
- 相关：[TEB 迁移](TEB_MIGRATION_20261125.md) · [机载架构](ONBOARD_ARCHITECTURE.md) · [部署清单](../../operations/deployment-checklist.md)

## 1. 这条轨道是什么

把 CMU 的 `local_planner` + `pathFollower`（Ji Zhang 的 SubT/隧道栈，BSD）接到 Lite2 上，作为
move_base+TEB 之外的第二个局部规划后端，同时用 `terrain_analysis` / `terrain_analysis_ext` 的
地形高程判定替代 octomap 作为建图后端。

vendor 侧的交换（2026-11-29，工作树内尚未提交）：

| 动作 | 路径 |
| --- | --- |
| 删除 | `ros1_ws/src/vendor/Lite3_Navigation/`（含 fast_gicp 及 Eigen/Sophus/nvbio/pybind11、hdl_localization、ndt_omp、teb_local_planner） |
| 删除 | `ros1_ws/src/vendor/m-explore/`（`host_ui/app/explore.py` 的算法归因文本仍保留在 [host_ui/THIRD_PARTY_NOTICES.md](../../../host_ui/THIRD_PARTY_NOTICES.md)） |
| 新增 | `ros1_ws/src/vendor/cmu_exploration/`＝`local_planner` + `terrain_analysis` + `terrain_analysis_ext`（18 个文件，29 MB） |
| 新增 | `ros1_ws/src/cmu_lite2_bridge/`（本仓库自研节点，见 §3） |

`scripts/setup_catkin_ws.sh` 与根 `.ignore` 已同步到 `Lite3_SLAM + cmu_exploration`；
许可证状态见 [THIRD_PARTY_NOTICES.md](../../../THIRD_PARTY_NOTICES.md)（**上游许可证文件未随包保留，OPEN**）。

## 2. 怎么开关（默认不变）

| 环境变量 | 默认 | 取值 | 效果 |
| --- | --- | --- | --- |
| `LITE2_PLANNER_BACKEND` | `teb` | `teb` / `cmu` | `run_nav_stack.sh` 起 `run_cmu_navigation.sh` 还是 `run_teb_navigation.sh` |
| `LITE2_MAPPING_BACKEND` | `octomap` | `octomap` / `cmu` | `navigation_mapping.launch` 起 octomap_server 还是 include `cmu_tunnel_mapping.launch` |
| `LITE2_CMU_SETUP` | 未设 | built catkin `setup.bash` | `run_nav_stack.sh` 与 `run_cmu_navigation.sh` 都会 `--extend` source 它 |
| `AIRACE_SOURCE_ROOT` | `/home/ysc/airace_p6_onboard/source` | — | 脚本内定位 launch/adapter |

两个开关**都默认在旧后端**，所以不动 env 的部署档行为与本轨出现之前一致。`run_cmu_navigation.sh`
要求 ROS master 已在跑，否则退出码 2；adapter 或 launch 任一退出即整脚本退出（不静默重启）。

## 3. 话题与坐标系

`cmu_lite2_bridge`（`ros1_ws/src/cmu_lite2_bridge/src/cmu_lite2_bridge_node.cpp`，C++14/catkin）
把机上游标喂给 CMU 栈，并复用 `lite2_sim/hardware/navigation_height/height_projection.hpp`
（CMake 用相对路径 include，**两处共享同一份头文件**）：

| 方向 | 话题 | 说明 |
| --- | --- | --- |
| 入 | `odom_topic`（默认 `/airace/odometry/imu_filtered`）、`cloud_topic`（默认 `/rslidar_points_self_filtered`） | 与 TEB 轨同源 |
| 入 | `/terrain_map`、`/terrain_map_ext` | terrain_analysis 的输出，回灌做高度校正 |
| 出 | `/state_estimation`、`registered_scan` | CMU 栈期望的里程与配准云 |
| 出 | `/projected_map`（`OccupancyGrid`，latched，默认 2.5 Hz，0.05 m/格，40 m） | move_base 与 CMU 共用的 2D 占据 |
| 出 | `/airace/cmu/terrain_map`、`/airace/terrain_obstacles`、`/map_clearing`、`/cloud_clearing` | 校正地形与清空信号 |
| 服务 | **`/octomap_server/reset`** | 名字沿用 octomap，使现有复位调用不改；两个后端同时起会撞名 |

坐标系：`map_frame=map`、`base_frame=base_link`，`cmu_local_planner.launch` 额外发两条恒等静态 TF
`base_link→vehicle`、`base_link→sensor`（车辆尺寸 0.65×0.45 m，`vehicle_height` 默认 0.65）。
`localPlanner` 的 `/terrain_map` 被 remap 到 `/airace/cmu/terrain_map`。

## 4. 安全契约（与 TEB 轨同一条线）

`cmu_cmd_vel_adapter.py` 直接复用 `teb_cmd_vel_adapter` 的 `TebRelayCore` / `TebRelayServer`，
**Unix socket 线协议零改动**，`OnboardNode` / `TebSuggestionBackend` / `SafetyCore` 不需要改：

- socket 默认 `/dev/shm/airace-teb.sock`（`~socket_path`，或 `AIRACE_TEB_EXPORT_SOCK` / `config.teb_motion.socket_path`）
- `pathFollower` 的 `/cmd_vel` 被 remap 到 `/airace/cmu/cmd_vel`，adapter **只在目标活跃期间**订阅它，
  转成 socket 里的 cmd_vel；永不直发 `/cmd_vel` 或厂商桥（符合 CLAUDE.md 运动边界）
- 钳制默认 `+0.35 / −0.10 m/s`、`0.35 rad/s`（`min_linear` 硬下限 −0.10），比当前 TEB 档 1.0 m/s / 0.5 rad/s 更慢
- 节点启动即 latch `/stop = 2`；到点、取消、目标替换都会先 `/stop = 2` 再退订（fail-closed）
- 目标生命周期：`on_goal` 发 `/way_point` + ACTIVE → `on_twist` 只认当前 token（陈旧 token 返回 False）
  → `update_pose` 在平面距离 ≤ `0.25 m` 时判定到达并回 `STATUS_SUCCEEDED`；`on_tick` 重发航点与 ACTIVE 心跳

**与 TEB 轨的实质差异（上机前必须确认口径）**：

1. **没有 yaw 收敛判定**——目标是 `PointStamped`，`on_goal` 显式忽略 yaw。GOTO/RACE/终点 H 若要求到位朝向，
   这条轨道给不了。
2. 到点由 adapter 自己按位置距离判定并回 `STATUS_SUCCEEDED`，而 TEB 轨是"目标成功由当前 action 确认"。
   两者不是同一个成功语义，验收话术不能混用。
3. `checkObstacle=true` + `terrain_analysis` 的高程判障与 §11-28 那批 octomap 地面相对占据修正
   （`ground_band` / `projected_speckle` / `ramp_profile`）**是两套独立实现**：切到 `LITE2_MAPPING_BACKEND=cmu`
   时那批修正不参与；`obstacle_sensor_node` 的深度包络门禁也仍然在它自己的轨道上，不因 CMU 而开启。

## 5. 证据分级（不得往上说）

| 项 | 结论 | 等级 |
| --- | --- | --- |
| adapter 生命周期/钳制/停锁契约 | `lite2_sim/tests/test_cmu_tunnel_stack.py`（合成 fake adapter） | OFFLINE-ONLY |
| launch 的 remap、mapping/planner 双开关、`navigation_mapping.launch` 的 include 条件 | 同文件的 XML 断言 | OFFLINE-ONLY |
| `cmu_exploration` 三个包在 melodic 上能编译 | 未在 Xavier 或 WSL 跑过 catkin | UNVERIFIED |
| 桥接节点与 terrain_analysis 出图正确 | 无运行记录 | UNVERIFIED |
| 真机自主运动（GOTO/探索）走 CMU 轨 | 无 | NEEDS-HW，且属 S0 门禁轨道，需现场授权 + 物理急停 + 监护人 |
| 许可证合规 | 上游 LICENSE 未随包保留，上游仓库地址本仓库未留痕 | BLOCKED（再分发前需补） |

## 6. 上机前清单（按顺序）

1. catkin 构建成 `cmu_exploration` + `cmu_lite2_bridge`，产出 `LITE2_CMU_SETUP` 指向的 `setup.bash`。
2. 静态核对话题接线：`/projected_map` 有且仅有一个发布者；`/octomap_server/reset` 不与 octomap_server 并存。
3. 空转（`autonomyMode:=false`、断开 `/stop` 之外的运动）确认地形图与高度阈值
   （`minRelZ −1.5 / maxRelZ 0.55`、`ceilingFilteringThre 1.2`、`terrainUnderVehicle −0.40`）匹配实测包络。
4. 补齐 `THIRD_PARTY_NOTICES.md` 的 CMU 许可条目。
5. 短行程低速点动（≤0.35 m/s 已由 adapter 钳死），并确认无 yaw 是否满足当次任务的到点定义。
