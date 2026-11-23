# 障碍观测标定与 A/B 2026-11-21（Xavier 现场）

## 标定条件

- 机器人站立（basic=6）、**解除使能**、无任务，停在走廊；工具只订阅、不发布、不下发运动。
- ROS Melodic；`/rslidar_points` 10.0 Hz、`/odom` 10.0 Hz、`/tf_static` 可用。
- 静态 TF `base_link -> rslidar`：`[0.243, 0, 0.058]`（取自 TF，非卷尺实测）。

```bash
source /opt/ros/melodic/setup.bash
cd /home/ysc/airace_p6_onboard/source/lite2_sim/hardware
python3 calibrate_obstacle_sensor.py \
  --output obstacle_profile.json --evidence obstacle_profile_evidence.json \
  --seconds 10 --decimate 16 --min-obstacle-height 0.20 --obstacle-height 0.90
```

## 运行时 profile（`obstacle_profile.json`，decimate 16）

| 项 | 值 |
| --- | --- |
| 自检 | **valid=true**，942 点，11 个区域 |
| 点云 | 1800×16，**decimate 16**（113 列），方位递减 |
| 地面 | 残差 p95 20.4 mm，σ 8.5 mm，不确定度 30.4 mm（同一次静止扫描） |
| 检测带 | **0.20–0.90 m**，最小可检宽度 **0.20 m**，距离 0.5–2.5 m |
| 传感器/里程计超时 | 0.5 / 0.5 s，最大里程计间隔 0.3 s，对齐余量 0.30 m |
| 运动上限（观测有效条件） | 0.1 m/s、0.1 rad/s，位姿误差 0.02 m |

`obstacle_profile_decimate4.*` 为高保真参考（自检 valid，3551 点/22 区域），处理太慢，未用于运行。

### 为什么用 decimate 16

| decimate | 列数 | 自检 | 单帧处理（热身后） |
| --- | --- | --- | --- |
| 4 | 450 | valid | **341 ms 中位**（10 Hz 下大量 `processing_exceeded_sensor_timeout`） |
| 8 | 225 | valid | ~170 ms（10 Hz 下仍会积压） |
| 12 | 150 | **invalid**（角覆盖不足） | — |
| 16 | 113 | valid | **85 ms 中位 / 125 ms 最大**，实测 **39/39 帧有效** |

`point_cloud2.read_points` 单帧 0.42 s 是首因；节点已有的 numpy 二进制解析（`_ordered_columns_numpy`，
与 GitHub 上 `ros_numpy.point_cloud2` 同类做法）把它降到 ~15–46 ms，剩余瓶颈是
`cloud_observation` 的纯 Python 逐点/逐列处理，因此降低列数保实时。

## A/B 观测（第一组：走廊内已摆放）

`/airace/obstacles` 连续 10 帧（约 1 s）：

| 指标 | 值 |
| --- | --- |
| 有效帧 | **10/10 valid** |
| 点数 / 区域 | 929–934 / 12–13 |
| 正前方最近障碍（x>0.3，|y|<0.6） | **1.368–1.387 m**（10 帧波动 <2 cm） |
| 正前方锥内点数 | 4–6 |
| 全向最近点 | 0.244–0.253 m |
| x 范围 | -2.08 … 2.54 m |
| 对齐误差上界 | 0.13–0.20 m（< 0.30 m 余量） |

结论：观测链路在 10 Hz 下稳定有效，正前方 ~1.37 m 的物体被连续稳定检出。
待现场确认该物体是什么（箱子/人员），并补 0.5 m、1.0 m 位置与空走廊无误报的对照。

## 低矮障碍极限（水杯 @ 0.5 m）

用户在前方约 0.5 m 放了一个水杯（约 10–15 cm 高）。连续 8 帧观测：

| 项 | 结果 |
| --- | --- |
| 有效帧 | 8/8 |
| 正前方锥（x>0.3，\|y\|<0.35）点数 | **0**（全部 8 帧） |
| 前向距离分箱 0.30–0.70 / 0.70–1.20 / 1.20–2.10 m | 0 / 0 / 0 |

把高度下限压到 0.10/0.12/0.15 m、近距降到 0.4 m 后重新标定，全部
`insufficient_ray_height_or_angular_coverage`——**不是参数问题，是几何限制**：

- 雷达安装高度 = 地面到雷达（0.429 m）+ 0.058 m ≈ **0.487 m**；RS-LiDAR-16 垂直视场约 ±15°。
- 距离 d 处最低可见高度 ≈ 0.487 − 0.268·d：
  - 0.5 m → 最低可见 **0.353 m**
  - 0.7 m → 最低可见 0.30 m
  - 1.1 m → 最低可见 0.20 m
  - 1.4 m → 最低可见 0.12 m

因此 **0.20 m 以下/贴近的障碍在这条雷达链路上不可见**，水杯（≤0.15 m @0.5 m）在物理上
不会产生回波；同样，0.3 m 高的箱子在 0.5 m 处也低于最低可见高度。这与过滤策略无关。

可选的补齐方式（未实现）：用前向对齐深度相机（424×240，近距可见）做**近距离障碍层**，
输出 base_link/map 坐标的低矮障碍点，接入控制台局部代价图（`nav.ingest_obstacles` 已就绪）
或桥接守卫；雷达链路继续负责 0.20 m 以上、约 1.1 m 以外的障碍。

## 物理 A/B 待补项

1. 物体在 0.5 m、1.0 m 的前向检出（预期 `nearest_forward_m` 跟随）。
2. 移走物体后空走廊：正前方锥内点数应降为 0（侧墙仍会被检出，属真实障碍）。
3. 人员站立 1.5 m：`kind=person` 的观测由上层策略使用（控制台局部层），当前节点只输出几何点。
4. 低矮障碍（接近 0.20 m）与薄桌腿的检出率。

## 尚未接入

- 桥接 `~obstacle_calibration`（`calibrated=true` + 实测机身包络）与 `AIRACE_OBSTACLE_GATE=1` 未设置，运动仍被门禁拦住。
- 控制台局部代价图的数据源（`status["obstacles"]`）尚未转发，绕行/人员先停后走还未生效。