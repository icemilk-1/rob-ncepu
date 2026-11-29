# live 输入时间域修复与零速自检（2026-11-22）

## 根因

- `live_inputs.py ros2` 以**源时间戳**发布镜像消息；容器内 TF 缓存里没有点云时间戳对应的变换，`Message Filter` 把每条点云判为 “earlier than all the data in the transform cache” 并丢弃。
- 结果：local/global `obstacle_layer` 的 `observation buffer` 34–38 s 不更新；NavFn 无近场路径；relay 收不到 cmd_vel。与 graph 白名单无关（graph 已 active）。

## 修复（用户授权，超出 C1/C2 冻结范围）

- `lite2_sim/nav2/live_inputs.py`（包内 sha256 `b0619656560dc7a8…`）：
  - `ros2` 侧记录最新镜像 TF 的 header stamp；
  - `odom` / `rslidar_points` / `map` 发布前把 header stamp 对齐到该 TF stamp；
  - `tf`/`tf_static` 保持源时间；不改源数据、不移动时钟。
- `run_field_replay.sh`（包内 `31cde5464d36e519…`）：live 分支的 `input.log` 改写到 `/field/export/input.log` 便于取证。
- 备份：包内 `*.bak_timedomain_20261122`。

## 零速 live 自检：PASS

- 输入：`map=275x463`、`cloud=27703`、local 120x120。
- Nav2：`NavFn path: 31 poses`；`MPPI vx=0.016 m/s, wz=0.009 rad/s`。
- relay：`cmd_vel stats: frames=1 nonzero=1 max_linear=0.0162 max_abs_wz=0.0091 topic=cmd_vel`。
- 主机适配器：`messages=6`、`max_seq=6`、`rejected=0`；两条 `goal_invalid`。
- 代价地图：`Message Filter dropping` **5**（修复前 26）、`observation buffer not updated` **33**（修复前 365）；尾部 0.39 s 为容器收尾时刻的边界值。
- `localization.valid=True`、`graph_health="active"`、`motion_source=custom`；**无运动、无 8720 WS、桥未重启**。
- 等级：**VERIFIED（live 零速自检：真实传感器 → Nav2 → relay 非零速度建议；无运动授权）**。

## 注意

- 该修复改动的是 2b 的 `lite2_sim/nav2/live_inputs.py`，不在 FREEZE-C1C2 列表内；应由 2b 纳入下一次冻结（哈希已记录）。
- 剩余 5 条 drop / 33 条 buffer 警告集中在启动与收尾边界，需在后续长跑中观察是否持续。
- 证据：`relay_live_shadow.log`、`timedomain_nav2.log`、`timedomain_relay.log`、`timedomain_input.log`。

## 下一步

- 零速自检已过，可进入 runbook：不 arm → arm 不给目标（safety.output 恒 0）→ 急停一次 → ≤0.5 m/≤0.3 m/s 短行程 → 1 m GOTO。
- 需现场确认物理急停/监护人/操作员；电池快照 38%，建议先充电或换电池。
- v3 冻结（map_correction 诊断字段）尚未部署；桥侧 3.0 仍待桥现场窗口。