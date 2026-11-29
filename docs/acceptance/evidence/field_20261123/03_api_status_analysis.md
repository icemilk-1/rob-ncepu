# /api/status 连续采样分析（12 帧，~1 Hz，机器人本机 REST，只读）

- 来源：`03_api_status_samples.txt`（原始 12 帧全文）
- 认证：token 取自 onboard 进程 `/proc/6039/environ`，**未写入任何证据文件**
- 机器人 RTC=2018；时间只用采样序号 `i` 与相对秒 `t`，`server_time` 仅作帧间隔参考

## 帧间隔（server_time 差）

`1.336, 1.352, 1.268, 1.332, 1.301, 1.264, 1.234, 1.178, 1.249, 1.180, 1.201` (s)

## 逐帧表

| i | t_s | link | loc.valid | exact_tf | loc.reason | loc.age_s | mc_valid | mc_reason | mc_age_s | n2.conn | n2.last_error | n2.msg | n2.rej | n2.seq | estop | motion_en | out.lin | out.ang | out.src | armed | exec.reason | ready.stage | nav.state | navigation.state | x | y | yaw_deg | frame_age_s | batt |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 0 | T | T | T | matched_at_cloud_stamp | 0.57 | T | original_graph_correction_valid | 936.29 | F | connect:[Errno 2] No such file or directory | 0 | 0 | -1 | F | F | 0 | 0 | idle | F | onboard_control_unavailable | LOCALIZATION_READY | cancelled | READY | -0.29 | -0.02 | -1.99 | 0.07 | 89 |
| 2 | 1 | T | T | T | matched_at_cloud_stamp | 0.31 | T | original_graph_correction_valid | 937.62 | F | connect:[Errno 2] No such file or directory | 0 | 0 | -1 | F | F | 0 | 0 | idle | F | onboard_control_unavailable | LOCALIZATION_READY | cancelled | READY | -0.29 | -0.03 | -1.99 | 0.04 | 89 |
| 3 | 2 | T | T | T | matched_at_cloud_stamp | 0.34 | T | original_graph_correction_valid | 938.96 | F | connect:[Errno 2] No such file or directory | 0 | 0 | -1 | F | F | 0 | 0 | idle | F | onboard_control_unavailable | LOCALIZATION_READY | cancelled | READY | -0.29 | -0.02 | -1.97 | 0.06 | 89 |
| 4 | 4 | T | T | T | matched_at_cloud_stamp | 0.22 | T | original_graph_correction_valid | 940.24 | F | connect:[Errno 2] No such file or directory | 0 | 0 | -1 | F | F | 0 | 0 | idle | F | onboard_control_unavailable | LOCALIZATION_READY | cancelled | READY | -0.29 | -0.02 | -1.97 | 0.02 | 89 |
| 5 | 5 | T | T | T | matched_at_cloud_stamp | 0.26 | T | original_graph_correction_valid | 941.57 | F | connect:[Errno 2] No such file or directory | 0 | 0 | -1 | F | F | 0 | 0 | idle | F | onboard_control_unavailable | LOCALIZATION_READY | cancelled | READY | -0.29 | -0.02 | -1.98 | 0.05 | 89 |
| 6 | 6 | T | T | T | matched_at_cloud_stamp | 0.25 | T | original_graph_correction_valid | 942.87 | F | connect:[Errno 2] No such file or directory | 0 | 0 | -1 | F | F | 0 | 0 | idle | F | onboard_control_unavailable | LOCALIZATION_READY | cancelled | READY | -0.29 | -0.02 | -1.98 | 0.03 | 89 |
| 7 | 7 | T | T | T | matched_at_cloud_stamp | 0.21 | T | original_graph_correction_valid | 944.13 | F | connect:[Errno 2] No such file or directory | 0 | 0 | -1 | F | F | 0 | 0 | idle | F | onboard_control_unavailable | LOCALIZATION_READY | cancelled | READY | -0.29 | -0.02 | -1.99 | 0.1 | 89 |
| 8 | 9 | T | T | T | matched_at_cloud_stamp | 0.16 | T | original_graph_correction_valid | 945.37 | F | connect:[Errno 2] No such file or directory | 0 | 0 | -1 | F | F | 0 | 0 | idle | F | onboard_control_unavailable | LOCALIZATION_READY | cancelled | READY | -0.29 | -0.03 | -1.97 | 0.04 | 89 |
| 9 | 10 | T | T | T | matched_at_cloud_stamp | 0.23 | T | original_graph_correction_valid | 946.55 | F | connect:[Errno 2] No such file or directory | 0 | 0 | -1 | F | F | 0 | 0 | idle | F | onboard_control_unavailable | LOCALIZATION_READY | cancelled | READY | -0.29 | -0.03 | -1.96 | 0.03 | 89 |
| 10 | 11 | T | T | T | matched_at_cloud_stamp | 0.27 | T | original_graph_correction_valid | 947.79 | F | connect:[Errno 2] No such file or directory | 0 | 0 | -1 | F | F | 0 | 0 | idle | F | onboard_control_unavailable | LOCALIZATION_READY | cancelled | READY | -0.29 | -0.02 | -1.98 | 0.09 | 89 |
| 11 | 12 | T | T | T | matched_at_cloud_stamp | 0.26 | T | original_graph_correction_valid | 948.98 | F | connect:[Errno 2] No such file or directory | 0 | 0 | -1 | F | F | 0 | 0 | idle | F | onboard_control_unavailable | LOCALIZATION_READY | cancelled | READY | -0.29 | -0.02 | -1.97 | 0.04 | 89 |
| 12 | 14 | T | T | T | matched_at_cloud_stamp | 0.15 | T | original_graph_correction_valid | 950.17 | F | connect:[Errno 2] No such file or directory | 0 | 0 | -1 | F | F | 0 | 0 | idle | F | onboard_control_unavailable | LOCALIZATION_READY | cancelled | READY | -0.29 | -0.02 | -1.98 | 0.05 | 89 |

## 翻转统计（相邻帧变化次数）

| 字段 | 变化次数 | 取值序列 |
|---|---|---|
| link | 0 | T |
| lvalid | 0 | T |
| exact | 0 | T |
| lreason | 0 | matched_at_cloud_stamp |
| mc_valid | 0 | T |
| nav2_conn | 0 | F |
| nav2_err | 0 | connect:[Errno 2] No such file or directory |
| estop | 0 | F |
| motion_en | 0 | F |
| nav_active | 0 | F |
| armed | 0 | F |
| exec_reason | 0 | onboard_control_unavailable |
| ready_stage | 0 | LOCALIZATION_READY |
| nav_state | 0 | cancelled |
| nav2_state | 0 | READY |

## 关键整块（第 1 帧 / 第 12 帧）

### 帧 i=1

**nav2**
```json
{
 "enabled": true,
 "connected": false,
 "socket_path": "/dev/shm/airace-nav2-export/airace-nav2.sock",
 "messages": 0,
 "rejected": 0,
 "last_seq": -1,
 "age_s": null,
 "last_error": "connect:[Errno 2] No such file or directory",
 "result": null,
 "result_pending": false
}
```

**localization**
```json
{
 "pose_gate": {
  "map_odom": {
   "streak": 0,
   "offset_m": 0.0,
   "step_deg": null,
   "sample_stamp_s": 1517156081.647038,
   "violation_reason": null,
   "would_accept": true,
   "dt_s": 0.9011440277099609,
   "state": "tracking",
   "baseline_stamp_s": 1517156080.745894,
   "reason": "within_bounds",
   "accepted": true,
   "step_m": 0.0016069912476575966
  },
  "reason": "",
  "pose_step": {
   "streak": 0,
   "offset_m": 0.35323419570922854,
   "step_deg": null,
   "sample_stamp_s": 1517156081.647038,
   "violation_reason": null,
   "would_accept": true,
   "dt_s": 0.10161709785461426,
   "state": "tracking",
   "baseline_stamp_s": 1517156081.647038,
   "reason": "within_bounds",
   "accepted": true,
   "step_m": 0.0016826063612486587
  },
  "correction": {
   "streak": 0,
   "offset_m": null,
   "step_deg": null,
   "sample_stamp_s": 1517155145.927633,
   "violation_reason": "baseline_established",
   "would_accept": true,
   "dt_s": null,
   "reset_reason": null,
   "state": "tracking",
   "baseline_stamp_s": 1517155145.927633,
   "reason": "baseline_established",
   "accepted": true,
   "step_m": null
  },
  "accepted": true,
  "mode": "shadow"
 },
 "odom_frame": "odom",
 "source_stamp_s": 1517156081.647038,
 "map_correction_accepted_at_receipt": true,
 "graph_activity_age_s": 0.03528115100004925,
 "map_correction_valid": true,
 "pose_monotonic_s": 989.2020623776406,
 "odom_pose_quat_xyzw": [
  0.003575636073946953,
  0.0005974856321699917,
  -0.017397157847881317,
  0.99984210729599
 ],
 "frame": "map",
 "odom_stamp_s": 1517156081.647038,
 "reason": "matched_at_cloud_stamp",
 "cloud_stamp_s": 1517156081.647038,
 "map_correction_current_max_age_s": 8.0,
 "yaw_deg": -1.99341163875225,
 "age_s": 0.5675646223594413,
 "map_pose_xyz_m": [
  -0.29062381386756897,
  -0.021780380979180336,
  -0.022901371121406555
 ],
 "graph_active": true,
 "graph_health": "active",
 "received_monotonic_s": 989.627175584,
 "odom_child_frame": "base_link",
 "graph_activity_max_age_s": 2.0,
 "odom_pose_xyz_m": [
  -0.29062381386756897,
  -0.021780380979180336,
  -0.022901371121406555
 ],
 "map_correction_currently_fresh": false,
 "map_correction_reason": "original_graph_correction_valid",
 "source": "exact_cloud_stamp_tf",
 "valid": true,
 "map_correction_source_stamp_s": 1517155145.927633,
 "exact_tf": true,
 "y": -0.021780380979180336,
 "x": -0.29062381386756897,
 "map_pose_quat_xyzw": [
  0.003575636073946953,
  0.0005974856321699917,
  -0.017397157847881317,
  0.99984210729599
 ],
 "map_correction_age_s": 936.2880797395136
}
```

**safety**
```json
{
 "estop": false,
 "estop_reason": "",
 "estop_engages": 0,
 "output": {
  "linear": 0.0,
  "angular": 0.0,
  "source": "idle",
  "zero_reason": "mode_not_ready",
  "flags": {
   "basic": 1,
   "ready_basic": 6
  }
 },
 "teleop": {
  "linear": 0.0,
  "angular": 0.0,
  "deadman": false,
  "age_s": 484.678889178
 },
 "nav_active": false,
 "counters": {
  "ticks": 19274,
  "zero_outputs": 18549,
  "clamped": 0
 },
 "motion_enabled": false,
 "reasons": [
  "matched_at_cloud_stamp",
  "onboard_control_unavailable"
 ]
}
```

**execution**
```json
{
 "armed": false,
 "mode_confirmed": false,
 "reason": "onboard_control_unavailable",
 "depth_age_s": 0.078,
 "depth_fresh": true,
 "pending": null,
 "last_error": ""
}
```

**readiness**
```json
{
 "observer_only": true,
 "stage": "LOCALIZATION_READY",
 "mode": "execute",
 "arm_allowed": false,
 "velocity_allowed": false,
 "arm_blocking": [
  "operator_link_timeout"
 ],
 "velocity_blocking": [
  "operator_link_timeout",
  "control_lease_missing",
  "execution_not_armed",
  "obstacle_input_error"
 ],
 "blocking": {
  "arm": "operator_link_timeout",
  "velocity": "operator_link_timeout"
 },
 "obstacle_source": "input_error",
 "obstacle_affects": "nonzero_velocity_only",
 "obstacle_guard": {
  "mode": "diagnostic_only",
  "source": "input_error",
  "ready": false
 },
 "at_monotonic_s": 989.829889855
}
```

### 帧 i=12

**nav2**
```json
{
 "enabled": true,
 "connected": false,
 "socket_path": "/dev/shm/airace-nav2-export/airace-nav2.sock",
 "messages": 0,
 "rejected": 0,
 "last_seq": -1,
 "age_s": null,
 "last_error": "connect:[Errno 2] No such file or directory",
 "result": null,
 "result_pending": false
}
```

**localization**
```json
{
 "pose_gate": {
  "map_odom": {
   "streak": 0,
   "offset_m": 0.0,
   "step_deg": null,
   "sample_stamp_s": 1517156095.946878,
   "violation_reason": null,
   "would_accept": true,
   "dt_s": 0.9034140110015869,
   "state": "tracking",
   "baseline_stamp_s": 1517156095.043464,
   "reason": "within_bounds",
   "accepted": true,
   "step_m": 0.002548248492849144
  },
  "reason": "",
  "pose_step": {
   "streak": 0,
   "offset_m": 0.35462608337402346,
   "step_deg": null,
   "sample_stamp_s": 1517156095.946878,
   "violation_reason": null,
   "would_accept": true,
   "dt_s": 0.10231304168701172,
   "state": "tracking",
   "baseline_stamp_s": 1517156095.946878,
   "reason": "within_bounds",
   "accepted": true,
   "step_m": 0.0017871612931291189
  },
  "correction": {
   "streak": 0,
   "offset_m": null,
   "step_deg": null,
   "sample_stamp_s": 1517155145.927633,
   "violation_reason": "baseline_established",
   "would_accept": true,
   "dt_s": null,
   "reset_reason": null,
   "state": "tracking",
   "baseline_stamp_s": 1517155145.927633,
   "reason": "baseline_established",
   "accepted": true,
   "step_m": null
  },
  "accepted": true,
  "mode": "shadow"
 },
 "odom_frame": "odom",
 "source_stamp_s": 1517156095.946878,
 "map_correction_accepted_at_receipt": true,
 "graph_activity_age_s": 0.009381411999925149,
 "map_correction_valid": true,
 "pose_monotonic_s": 1003.5019028510875,
 "odom_pose_quat_xyzw": [
  0.0033994889818131924,
  0.0007919230847619474,
  -0.0172863956540823,
  0.9998445510864258
 ],
 "frame": "map",
 "odom_stamp_s": 1517156095.946878,
 "reason": "matched_at_cloud_stamp",
 "cloud_stamp_s": 1517156095.946878,
 "map_correction_current_max_age_s": 8.0,
 "yaw_deg": -1.9806556775203292,
 "age_s": 0.15305393091250608,
 "map_pose_xyz_m": [
  -0.2910529673099518,
  -0.022338395938277245,
  -0.024349376559257507
 ],
 "graph_active": true,
 "graph_health": "active",
 "received_monotonic_s": 1003.636911831,
 "odom_child_frame": "base_link",
 "graph_activity_max_age_s": 2.0,
 "odom_pose_xyz_m": [
  -0.2910529673099518,
  -0.022338395938277245,
  -0.024349376559257507
 ],
 "map_correction_currently_fresh": false,
 "map_correction_reason": "original_graph_correction_valid",
 "source": "exact_cloud_stamp_tf",
 "valid": true,
 "map_correction_source_stamp_s": 1517155145.927633,
 "exact_tf": true,
 "y": -0.022338395938277245,
 "x": -0.2910529673099518,
 "map_pose_quat_xyzw": [
  0.0033994889818131924,
  0.0007919230847619474,
  -0.0172863956540823,
  0.9998445510864258
 ],
 "map_correction_age_s": 950.1724065245136
}
```

**safety**
```json
{
 "estop": false,
 "estop_reason": "",
 "estop_engages": 0,
 "output": {
  "linear": 0.0,
  "angular": 0.0,
  "source": "idle",
  "zero_reason": "mode_not_ready",
  "flags": {
   "basic": 1,
   "ready_basic": 6
  }
 },
 "teleop": {
  "linear": 0.0,
  "angular": 0.0,
  "deadman": false,
  "age_s": 498.564314387
 },
 "nav_active": false,
 "counters": {
  "ticks": 19509,
  "zero_outputs": 18784,
  "clamped": 0
 },
 "motion_enabled": false,
 "reasons": [
  "matched_at_cloud_stamp",
  "onboard_control_unavailable"
 ]
}
```

**execution**
```json
{
 "armed": false,
 "mode_confirmed": false,
 "reason": "onboard_control_unavailable",
 "depth_age_s": 0.054,
 "depth_fresh": true,
 "pending": null,
 "last_error": ""
}
```

**readiness**
```json
{
 "observer_only": true,
 "stage": "LOCALIZATION_READY",
 "mode": "execute",
 "arm_allowed": false,
 "velocity_allowed": false,
 "arm_blocking": [
  "operator_link_timeout"
 ],
 "velocity_blocking": [
  "operator_link_timeout",
  "control_lease_missing",
  "execution_not_armed",
  "obstacle_input_error"
 ],
 "blocking": {
  "arm": "operator_link_timeout",
  "velocity": "operator_link_timeout"
 },
 "obstacle_source": "input_error",
 "obstacle_affects": "nonzero_velocity_only",
 "obstacle_guard": {
  "mode": "diagnostic_only",
  "source": "input_error",
  "ready": false
 },
 "at_monotonic_s": 1003.704114383
}
```
