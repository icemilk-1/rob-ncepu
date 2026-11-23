# 建图回放候选（离线）

本目录只放与生产隔离的回放 launch 与清单。**不会**改写 `lite2_sim/hardware/navigation_mapping.launch`。

| 文件 | 作用 |
| --- | --- |
| `baseline.launch` | 生产参数原样，仅 `use_sim_time` + 去掉雷达驱动 |
| `turns.launch` | 仅加密转弯关键帧角/时间阈值 |
| `ray_origin.launch` | 使用扫描时刻的雷达原点生成自由射线 |
| `indoor_ground.launch` | 在正确射线原点基础上，将拟合地面仅用于自由射线 |
| `ground.launch` | OctoMap 改订 `/obstacle_points`，高度窗透传；需外挂 `obstacle_cloud_node.py` |
| `bag_manifest.json` | 五段录包场景与话题清单 |

> **2026-11-15 对照：** 生产 `navigation_mapping.launch` 已将 `incremental_2D_projection` 改为 `true`（缓解大地图全量二维重投影把 `/projected_map` 压到约 0.67 Hz）。请用上方命令重新生成本目录 launch，使 baseline/turns/ground 与生产一致。本改动只针对刷新率，**不声称**建图精度提升。

## 生成

```powershell
python host_ui/tools/build_mapping_replay.py --profile baseline --out research/mapping_replay/baseline.launch
python host_ui/tools/build_mapping_replay.py --profile turns --out research/mapping_replay/turns.launch
python host_ui/tools/build_mapping_replay.py --profile ground --out research/mapping_replay/ground.launch
python host_ui/tools/build_mapping_bag_manifest.py
```

## 回放规则

1. 使用与实机隔离的 ROS master。
2. `rosbag play --clock`，只放原始 `/rslidar_points` 与必要 TF；不要回放历史 `/odom`、`/projected_map`。
3. 每次只跑一个候选；清空进程与地图后再换下一个。
4. 用 `host_ui/tools/compare_mapping_replay.py` 对比指标；未获操作者确认前不得改生产 launch。

## 相关工具

- 关键帧角度语义：`lite2_sim/hardware/inspect_keyframe_angle_semantics.py`
- 地面相对高度分离：`lite2_sim/hardware/ground_relative_filter.py`
- 回环关键帧重建：`lite2_sim/hardware/keyframe_occupancy_rebuild.py`
- FAST-LIO2 输入门禁：`host_ui/tools/fastlio_input_gate.py`


## 走廊误占据回放

在 ROS Melodic 环境中重新编译仓库内的 `octomap_server`，并加载它所在
catkin 工作区的 `devel/setup.bash`。用 `rospack find octomap_server` 确认
回放启动的是重编译的包。两种候选沿用同一个 `/filtered_points` 输入和
`/projected_map` 输出。

```powershell
python host_ui/tools/build_mapping_replay.py --profile baseline --out replay/baseline.launch
python host_ui/tools/build_mapping_replay.py --profile ray_origin --out replay/ray_origin.launch
python host_ui/tools/build_mapping_replay.py --profile indoor_ground --out replay/indoor_ground.launch
```

采集空走廊、沿同一位置放置及移走箱子或细杆、转弯回环三组数据。
每组对三个配置使用同一录包和同一回放速度。每次重启 OctoMap，从空树开始。
可以同步录制 `/filtered_points`、`/projected_map` 和图优化 TF 诊断，便于
把地图上的误点追溯到输入观测。回放时只发布生成 SLAM 所需的原始传感器
话题和由外部发布者负责的 TF，避免与 launch 新生成的 TF 重复。

按实测标出走廊中央通行区、两侧墙线、障碍轮廓和未观测区。将三张地图
对齐到相同世界坐标，比较中央误占据格数、墙体断裂长度、可见障碍的占据
保留情况、未观测区误清除数量和地图延迟 P95。记录移走障碍到观测射线清除的
时间。如果重影集中在位姿图校正之后，同时比较校正前后的墙线与 TF。

若将 OctoMap 构建在单独的 catkin 工作区，在 Xavier 的 `/etc/airace/nav.env`
中设置 `LITE2_OCTOMAP_SETUP` 为该工作区的 `devel/setup.bash`。
通过以上对照后，可在同一个文件中设置
`LITE2_OCCUPANCY_PROFILE=indoor_ground`，并使用新建图会话。若需要回退，
设为 `baseline` 并从空树开始。雷达及定位输入保持同一路径，因此三组回放可
直接比较定位轨迹。
