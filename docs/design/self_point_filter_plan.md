# 自点云过滤与未知区语义：落地计划（2026-11-22 调研结论）

来源：28 个研究代理并行检索 GitHub/ROS 社区，24 条候选、21 条经逐条抓取核实。完整证据见会话工作流记录；
关键来源随条目附带。目标：消除站立/行走时机器人自身点云在 `/projected_map` 脚下形成的 occupied/unknown 伪影，
同时保留真实近距障碍。

## P0（配置级，已部分生效）

- `explore.start_inflate_m=0.10`（已部署）、`explore.start_exit_m=0.0→0.60`（建议改为 0.60，扩大起点气泡区）、
  `nav.allow_unknown=true`（已部署，规划/跟踪/起点气泡全链路已贯通）、`nav.inflate_m` 本批按 0.45 保持，**2026-11-29 操作员改仓库默认为 0.30**（窄通道档，低于机身外接半径 0.372，启动即告警）。
- 依据：`docs/acceptance/first_goto_20261122.md` run4/run9/run14。

## P1（建图参数，需重启 nav-stack 并重建地图）

1. **octomap 高度过滤**（`lite2_sim/hardware/navigation_mapping.launch` L231–237）：
   - `pointcloud_min_z: 0.15 → 0.35`（保守）/ `0.45`（激进）——影响 3D 插入；
   - `occupancy_min_z: 0.0 → 0.30`（保守）/ `0.45`（激进）——只影响 2D 投影发布。
   - 来源：OctoMap OctomapServer.cpp（kinetic/0.6.7，PassThrough 裁输入 z；occupancy_min_z 仅发布阶段）。
   - 风险：低矮椅腿/箱子会从 2D 图消失；`filter_ground=false` 时 z 在 map 系，需先核对地面高度。
2. **hdl_graph_slam 近场截断**（同 launch L86）：
   - `distance_near_thresh: 0.4 → 0.50`（保守）/ `0.60`（激进），`base_link_frame=base_link` 不变。
   - 来源：koide3/hdl_graph_slam prefiltering_nodelet.cpp（按到雷达原点欧氏距离剔除，无 z 裁剪）。
   - 风险：贴墙 <0.6 m 的真实障碍会一起删除，窄走廊可能连墙删除。

## P2（系统性自过滤，需新节点/实测）

- 首选 `ros-melodic-robot-body-filter`（URDF collision + TF contains/shadow）：`sensor/min_distance 0.2`、
  `filter/do_contains_test true`、`filter/do_shadow_test true`、`body_model/inflation/padding 0.02`；
  需要正确 URDF 与 base_link→rslidar TF。来源：ctu-vras/robot_body_filter。
- 低成本替代：现有 CropBox（launch L64–74，`LITE2_SELF_FILTER=true`）当前盒 `x[-0.75,0.15] y±0.35 z[-1.5,0.25]`
  （rslidar 系）未经实测，可能连同真实近障碍一起删；先确认部署开启状态与点云话题，再现场标定。

## 建议实施顺序

1. 先做 P1-2（近场截断 0.50）→ 重建地图，观察脚下 occupied 是否消失、贴墙是否仍保留；
2. 再评估 P1-1（高度过滤，保守值）→ 关注低矮障碍漏检；
3. 探索阶段前部署障碍节点+标定（`AIRACE_OBSTACLE_GATE=1`），恢复独立碰撞门禁；
4. 若 P1 仍不够，部署 robot_body_filter（P2）。

所有更改都必须以"重建地图 + 空旷走廊验证（起点/贴墙/低障碍三组）+ 证据留档"闭环。