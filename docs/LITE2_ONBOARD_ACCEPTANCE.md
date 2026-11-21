# Lite2 机载开机自启与真实导航验收记录

## 交付物

- `lite2_sim/onboard` 复用既有 HostNode、MissionLedger、A* / Pure Pursuit、ROS ingress 和唯一执行桥，提供 8720 HTTP/WS API。
- `onboard_lite/api.py` 仅保留旧入口兼容包装，不创建第二个 HTTP 或速度控制链。
- `deploy/lite2_autostart/run_nav_stack.sh` 启动既有 ROS ingress 与 `lite2_sim/hardware/navigation_mapping.launch`，默认复用机载雷达驱动，不创建第二个 ROS master。
- `deploy/lite2_autostart/airace-nav-stack.service` 负责传感器、建图、定位和现有导航运行时。
- `deploy/lite2_autostart/airace-web-console.service` 负责 HTTP 服务。
- `deploy/lite2_autostart/deploy_xavier.ps1` 同步、安装并启用服务。
- `deploy/lite2_autostart/rollback.sh` 一键停止、禁用并删除本次 unit。

## 已执行验证

- 本地 `python -m py_compile onboard_lite/api.py onboard_lite/nav_stack.py` 通过。
- 通过 Windows Credential Manager 中已有的 Lite2 凭据完成 Xavier 同步和安装。
- `systemctl is-enabled airace-nav-stack.service airace-web-console.service` 返回 `enabled`。
- 重启 Xavier 后两个 unit 的 enable 状态保留，web service 恢复到 `0.0.0.0:8720`。
- Windows 端访问 `http://192.168.1.103:8720/api/health` 成功。
- `/api/status` 返回真实 `navigation.state=NOT_READY`、`safety.motion_enabled=false`，原因包含 `stale_map`、`stale_or_unmatched_pose`。
- `/api/map` 返回空地图，`/api/path` 返回空路径。
- `/api/goto` 在地图/定位/操控条件不足时返回 HTTP 409，`/api/stop` 返回 200。
- `/airace/cmd_vel` 没有本次服务新增的发布者。
- ROS ingress Unix socket 以 `ysc:ysc` 创建，web 服务可连接。当前 ingress 报告没有有效点云、定位或地图数据。
- nav service 已增加雷达发布者预检。当前检测到 `/rslidar_points` 无发布者后自动启动 `rslidar_node`，随后 `/rslidar_points` 出现 `/cloud_node` 发布者。实测仍没有点云消息，`/odom`、TF 和地图没有有效数据。

## 安全状态

- systemd 默认不提供操作者任务，且 bridge 控制租约、定位、地图、深度、雷达、障碍标定均需通过既有运行时门禁。控制 socket 仅用于既有执行桥，不绕过门禁。
- `/airace/obstacles`、地图、里程计任一缺失或超过 `LITE2_DATA_MAX_AGE_S` 时，`POST /api/goto` 返回 HTTP 409 和具体拒绝原因。
- `POST /api/stop` 不依赖导航就绪状态，尝试通过唯一 `/airace/cmd_vel` 发布者发送零速，并返回可观测发布结果。
- 没有障碍数据和实机急停/失联停车证据时，`MOTION_PASS` 不成立。

## 当前失败项

- Xavier ROS 日志报告 `hdl_graph_slam/PrefilteringNodelet` 和 `hdl_graph_slam/ScanMatchingOdometryNodelet` 未在 nodelet plugin registry 中加载，`map2odom_publisher.py` 也受现有 ROS/rosdep 环境影响退出。该问题属于机载 ROS 构建/overlay 状态，不能通过网页服务绕过。
- `/airace/obstacles` 没有有效标定输入，GOTO 仍被安全门禁拒绝。
- 雷达驱动节点已注册但无有效 UDP 点云输入，`rostopic echo -n 1 /rslidar_points` 在观测窗口内无消息。需要现场检查雷达供电、网线、设备地址 `192.168.1.201` 以及 MSOP/DIFOP 端口 `6699/7788`。
- Xavier 的 `eth0` 为 `192.168.1.103/24`，可 ping 通 `192.168.1.201`，但设备端口探测和 ROS 点云观测均无数据，说明链路可达仍不足以证明雷达正在输出。

## 等级

- `AUTOBOOT_PASS`：部分通过。服务已安装、启用，web service 经重启恢复。导航 unit 当前因 ROS nodelet 插件错误反复失败，不能给出完整通过结论。
- `NAV_READY_PASS`：未通过。`hdl_graph_slam/PrefilteringNodelet` 和 `ScanMatchingOdometryNodelet` 在当前 Xavier ROS overlay 中加载失败，地图、里程计和 TF 无有效数据。
- `MOTION_PASS`：未验收。障碍标定、低速点动、停车和失联停车均未获得实机证据。

## Xavier 现场命令

```bash
export AIRACE_NAV_LAUNCH='roslaunch <existing-package> <existing-launch>.launch'
export AIRACE_SOURCE_ROOT=/home/ysc/airace_p6_onboard/source
./deploy/lite2_autostart/install.sh
systemctl is-enabled airace-nav-stack.service airace-web-console.service
systemctl is-active airace-nav-stack.service airace-web-console.service
curl -s http://127.0.0.1:8720/api/health
curl -s http://127.0.0.1:8720/api/status
curl -s http://127.0.0.1:8720/api/map
curl -s -X POST http://127.0.0.1:8720/api/goto -H 'Content-Type: application/json' -d '{"x":1,"y":2,"yaw":0,"frame_id":"map"}'
```

## 2026-11-21 最终重启复核（当前结论）

- 修复了机载控制交接：安装脚本在普通 `host` 状态下持久化 `{"mode":"release"}`，并保留 `estop` / `remote_takeover` 锁存状态；桥接服务的真实 ExecStart 目录也补齐了 `AIRACE_ONBOARD_DEPTH_TOPIC`。这避免了 bridge 因未交接或未配置深度 topic 反复退出。
- 再次重启 Xavier 后，`airace-vendor-bridge.service`、`airace-nav-stack.service`、`airace-web-console.service` 均保持 `enabled` 且 `active`；8720 从 Windows 恢复可访问。
- 启动后的真实 ROS 数据链已恢复：`/rslidar_points`（`/cloud_node`）、`/odom`（`/velodyne_nodelet_manager`）、`/projected_map`（`/octomap_server`）均有发布者。ingress 记录 363 个点云、319 个精确时间戳匹配、有效 `map→odom` 校正；`/api/status` 返回 `navigation.state=READY`、`map/odom/tf=true`。
- `/api/map` 返回实际 214×218、0.05 m 分辨率 OccupancyGrid；`/api/path` 当前为空。一次受控 GOTO 请求返回 HTTP 409 `operator_link_timeout`，随后 STOP 返回 200；没有产生非零速度输出。
- bridge 当前持久化为 `release`，`armed=false`、`control_released`、深度无新鲜帧，`/airace/obstacles` 尚无有效标定发布者。以上门禁保持生效。

### 当前等级

- `AUTOBOOT_PASS`：通过。三项 systemd unit 已启用，重启后自动恢复，传感器/SLAM/定位数据链在等待启动完成后出现。
- `NAV_READY_PASS`：未完全通过。地图、里程计、TF 和状态驱动的 READY 已实测；尚缺通过操控租约的实际目标→路径验收，且障碍输入/标定未完成。
- `MOTION_PASS`：未通过。没有现场许可下的低速点动、停车反馈和失联停车证据；运动继续保持禁止。
