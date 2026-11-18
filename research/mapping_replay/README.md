# 建图回放候选（离线）

本目录只放与生产隔离的回放 launch 与清单。**不会**改写 `lite2_sim/hardware/navigation_mapping.launch`。

| 文件 | 作用 |
| --- | --- |
| `baseline.launch` | 生产参数原样，仅 `use_sim_time` + 去掉雷达驱动 |
| `turns.launch` | 仅加密转弯关键帧角/时间阈值 |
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
