# G3 只读预检快照（2026-11-22）

- 方式：机器人本机 REST GET `/api/status`（token 来自 `/etc/airace/web.env`，经 sudo 读取），**未连 WS、未 claim/arm/发任务**。
- 机器人时钟：2018-01-29 00:0x（RTC 未同步）；快照文件 `g1_status_snapshot.json`。
- 等级：**VERIFIED（真机只读快照，无运动）**；单帧快照，不等于连续时效验收。

## 部署一致性（G1）

| 文件 | 本地 = 机载 |
| --- | --- |
| `host_ui/app/node.py` | `88b847232dba6ab8…` MATCH |
| `lite2_sim/onboard/runtime.py` | `70618a5d1d392acd…` MATCH |
| `lite2_sim/onboard/nav2_suggestion.py` | `bfcc3d4b78a8ec3d…` MATCH |

- `WorkingDirectory=/home/ysc/airace_p6_onboard/source`；`ExecStart=…/deploy/lite2_autostart/run_web_console.sh`。
- 配置：`nav.motion_source=custom`、`nav2_motion.enabled=false`、`socket_path=""`、`stale_s=0.3/fresh_s=0.2`、`silence_reconnect_s=0`。

## 运行时与安全

- `runtime.location=onboard`、`mode=execute`、`motion_output_enabled=true`；`safety.motion_enabled=false`。
- `execution`：`armed=false`、`mode_confirmed=false`、`reason=onboard_control_unavailable`、`depth_age_s=0.076`、`depth_fresh=true`。
- `readiness`：`stage=LOCALIZATION_READY`；`arm_allowed=false`（`operator_link_timeout`）；`velocity_allowed=false`（`operator_link_timeout`、`control_lease_missing`、`execution_not_armed`、`obstacle_input_error`）；`obstacle_guard.mode=diagnostic_only`、`source=input_error`、`ready=false`。
- `safety.output`：`linear=0.0, angular=0.0, source=idle, zero_reason=mode_not_ready`；`basic=1`（趴姿）、`ready_basic=6`；`estop=false`；电池 95%。
- `last_stop=null`（无停车事件）；`safety` 计数 `ticks=zero_outputs=4035`。

## 定位 / 地图 / 传感器

- `localization`：`valid=true`、`age_s=0.29`、`exact_tf=true`、`frame=map`、`reason=matched_at_cloud_stamp`、`map_correction_valid=true`、`graph_activity_age_s=0.019`。
- `pose_gate`：`mode=shadow`；三层均 `state=tracking`、`reason=within_bounds`、`accepted=true`：
  - `map_odom.step_m≈0.0002`、`dt_s≈0.904`；
  - `pose_step.step_m≈0.001`、`offset_m≈0.355`、`dt_s≈0.102`；
  - `correction.step_m≈4.7e-9`、`step_deg=0`。
- `map_health`：`valid=true`、`age_s≈2.40`、`source_stamp≈1517155567.17`。
- `topics`：`map/odom/tf/obstacles` 均为 true；`execution.depth_age_s≈0.076`。
- **12 m 跳变样本**：本快照没有跳变，三层 step 均为正常量级；要取“跳变前后 `map_to_odom`/`transform_stamp`”必须在下一次真实运动/回环中采集（或从标定当时日志找回），当前只能记录“无异常样本”。

## 结论

- 只读链路、部署一致性、pose_gate shadow、地图/定位/深度新鲜度均正常；机器人趴姿、未使能、零速。
- 未连接 WS、未持操控权；N2 真实 GOTO 需要用户本人授权 + 站起/使能 + 现场操作员/物理急停/监护人，且先关闭上述 `readiness.velocity_blocking` 项。

## 进程与文件时间（“文件新、进程旧”检查）

- `airace-web-console` MainPID 24108，`ExecMainStartTimestamp=2018-01-29 00:10:40`。
- `nav2_suggestion.py` / `runtime.py` / `node.py` 的 ctime 均为 `2018-01-29 00:02:43`（文件写入早于进程启动）⇒ 运行时加载的是同步后的代码。
- 哈希：source 三文件与本地 MATCH；包内 `nav2/cmd_vel_relay.py` `9b5124d8…` 与本地 MATCH。

## 速度范围政策（操作员 2026-11-22）

- 操作员决定：速度/加速度/角速度**配置上限**按 **0–3（m/s、m/s²、rad/s）可调**；这是上限，不是推荐速度。已写入 `CLAUDE.md`，本地 `host_ui/config.json` 的 `max_accel_m_s2` 已改为 3.0。
- **机载当前生效值**（本快照）：`max_forward=2.0`、`max_yaw=2.0`、`max_accel=2.5`、`max_yaw_accel=3.0`、`first_motion=3.0`（经 min() 后实际仍 2.0/2.0/2.5）。要到 3.0 需同步 config + 重启 web-console；桥 `execution_guard` 仍 2.0，厂商手册前向上限 0.6 m/s。
- N2 实际档位按 runbook：1 m GOTO、≤0.3 m/s，不因上限调整而提高。