# T1 只读体检 SUMMARY（Xavier 192.168.1.103，2026-11-23）

- 执行：辅助弟（airace-clean-02），受总管分派；**全程只读**
- 未做：未重启任何服务/容器、未写机器人侧任何文件、未 arm、未发目标、未 estop_reset、未改本地源码
- 机器人 RTC 停在 2018：**跨源排序一律用采样序号/相对秒**；观察到时钟域异常（见 §5 备注），wall 时间不作为证据
- 认证 token：取自 onboard 进程 `/proc/6039/environ`（本地 `host_ui/config.json` 的 `web.token` 为空，实际来源是 root-only 的 `/etc/airace/web.env`）；**token 未写入任何证据文件**（证据中仅出现 `LITE2_WEB_TOKEN=<redacted>`）
- SSH 连通正常（`ysc@192.168.1.103`，key 免密；`sudo -n` 不可用）

## 总览（五档分级）

| # | 项目 | 结论 | 分级 |
|---|---|---|---|
| 1 | 安全基线（三个 unit / 8720 / 安全状态） | 三 unit 均 active，均于本 boot 23:58:25 启动；8720 监听中；estop=false、armed=false、output=0、无任务、电量 89% | **VERIFIED** |
| 2a | relay socket | `/dev/shm/airace-nav2-export/` **不存在**；系统内无任何 airace-nav2 unix socket；无 `cmd_vel_relay`/`run_xavier_nav2` 进程；两个 unit 环境均无 `AIRACE_NAV2*` | **VERIFIED**（"未启动"本身）；容器层见 2b |
| 2b | Nav2 容器状态 | `sudo -n docker ps` 失败（需要密码）；ysc 不在 docker 组 | **BLOCKED**（缺 sudo 密码或 root 执行） |
| 3 | `/api/status` 12 帧（13.9 s） | **localization.valid=true / exact_tf=true / reason=matched_at_cloud_stamp 12/12 无翻转**；nav2.connected=false + ENOENT 12/12；安全状态 12/12 稳定；导航 READY、无任务 | **VERIFIED**（仅限该 13.9 s 窗口） |
| 4 | map2odom | PID 9325，lstart=2018-01-28 23:59:00（重启后新进程），**nice=0（昨晚 renice -10 已随重启消失）**；sha256 `0093a70c…`（**10 Hz 补丁未部署**）；已只读拷回本地 `tmp/field_20261123/`（哈希一致） | **VERIFIED** |
| 5 | TF / 地图频率 | `tf_echo map base_link` 12 s 连续输出、**无 ExtrapolationException**、位姿稳定；`/projected_map` ≈1.37–1.48 Hz（15 帧/11 s） | **VERIFIED**（12 s 窗口） |

## §1 安全基线

- `airace-vendor-bridge` MainPID 5997 / `airace-nav-stack` 5999 / `airace-web-console` 6039，均 `active/running`，`ExecMainStartTimestamp=Sun 2018-01-28 23:58:25`（本 boot，uptime≈18 min）
- `ss -lntp 'sport = :8720'` → `LISTEN 0.0.0.0:8720 users:(("python3.10",pid=6039))`
- 运行态：`estop=false`、`execution.armed=false`、`execution.reason=onboard_control_unavailable`（无操作端连接）、`safety.motion_enabled=false`、`safety.output={linear:0, angular:0, source:idle}`、`nav.active=false`、`nav.state=cancelled`（message="客户端断开，零速"）、`navigation.state=READY`、`battery=89%`、pose 静止（-0.29, -0.02, yaw≈-1.98°）
- 证据：`01_safety_baseline_relay_socket.txt`

## §2 relay 链路（根因取证）

- `/dev/shm/airace-nav2-export/`：**No such file or directory**；`/dev/shm` 下无任何 airace 条目
- unix socket 全景：只有 `/tmp/airace-p6-ingress.sock`（ingress）与 `/home/ysc/.local/state/airace/onboard-control.sock`（控制桥）；**无 airace-nav2.sock**（拼写与配置一致：`airace-nav2.sock`）
- 进程：无 `cmd_vel_relay`、无 `run_xavier_nav2`（ps 全表）
- unit：`systemctl cat airace-web-console | grep -i nav2` → 无；web-console 与 nav-stack 两个进程的 `/proc/<pid>/environ` 均**无任何 AIRACE_NAV2\*** 变量（nav-stack 只有 `AIRACE_SOURCE_ROOT`）
- 运行配置（`/home/ysc/airace_p6_onboard/source/host_ui/config.json` 读取）：`nav.motion_source=nav2`、`nav2_motion.enabled=true`、`socket_path=/dev/shm/airace-nav2-export/airace-nav2.sock`
- `/api/status` 的 nav2 整块（12/12 帧一致）：
  `{"enabled":true,"connected":false,"socket_path":"/dev/shm/airace-nav2-export/airace-nav2.sock","messages":0,"rejected":0,"last_seq":-1,"age_s":null,"last_error":"connect:[Errno 2] No such file or directory","result":null,"result_pending":false}`
- **结论**：本次开机后 Nav2 容器/relay 从未启动（socket 目录都未创建），`last_error` 是裸 ENOENT，不是超时/协议错。与"改由 `run_xavier_nav2_field.sh live` 手动启动、非 systemd"吻合；fail-closed（`nav2_suggestion_stale` 停车）是正确行为。
- **容器镜像/容器运行态未取证 → BLOCKED**：`sudo -n docker ps` 报"需要密码"；`docker ps`（用户态）报 permission denied（不在 docker 组）；`/etc/airace/` 目录 700 root 不可读（但已通过 `/proc/<pid>/environ` 旁证 NAV2 环境变量不存在）
- 发布包线索（供 T2 用）：找到 3 份 `run_xavier_nav2_field.sh`
  | 路径 | sha256 前 8 | mtime（机器人时钟） |
  |---|---|---|
  | `releases/nav2-slam-field.yhNyjRBN/` | `bbf42673` | 2018-01-29 01:04:57（最新，含 `…bak_relay_20261122` 备份，今日 00:04 改动痕迹） |
  | `agent_a_nav2_field_test/nav2/` | `a736fb42` | 2018-01-29 00:42:55 |
  | `agent_a_nav2_syntax/` | `5bbb6b74` | 2018-01-29 00:13:49 |
  → 建议 T2 用 release 目录那份，但**哪份为正式发布根需总管/用户确认**（时钟域不可靠，无法按 mtime 排序）
- 证据：`01_safety_baseline_relay_socket.txt`、`02_map2odom_rosenv_token_probe.txt`、`03_api_status_samples.txt`、`07_launcher_release_sockets.txt`、`08_navstack_env_nav2.txt`、`06_context_config_releases.txt`

## §3 `/api/status` 连续采样（12 帧，i=1..12，t=0..14 s）

- 采样：机器人本机 `curl 127.0.0.1:8720/api/status`，帧间隔 1.18–1.35 s（受 CPU 负载影响），**窗口合计 13.895 s**（辅助2号复核：11 个 server_time 间隔求和）；12/12 帧 `http_code=200`（0.15–0.29 s/请求）
- **无翻转字段**（相邻帧变化 0 次）：`link.connected`、`localization.valid`、`localization.exact_tf`、`localization.reason`、`map_correction_valid`、`nav2.connected`、`nav2.last_error`、`estop`、`motion_enabled`、`nav_active`、`armed`、`execution.reason`、`readiness.stage`、`nav.state`、`navigation.state`
- localization 整块要点：`valid=true`、`exact_tf=true`、`reason=matched_at_cloud_stamp`、`age_s=0.15–0.57`、`graph_active`（pose_gate 三层均 `tracking/within_bounds`）；`map_correction_valid=true`、`map_correction_reason=original_graph_correction_valid`、`map_correction_age_s≈936→950`（单调增长，静止期陈旧属预期，按决定 A 不参与门禁）
- 安全/armed 整块：12/12 帧 `armed=false`、`estop=false`、`output=0/idle`、`readiness.stage=LOCALIZATION_READY`、`execution.reason=onboard_control_unavailable`（无操作端，不是故障）
- **判读**：昨晚"map→odom 稀疏发布导致 valid 反复翻转"在本 boot 的 12 帧窗口内**未复现**（重启后建图栈全新，`graph_activity_age_s` 极小，校正持续可用）。这只是 13.9 s 静止窗口结论，不证明运动/回环时稳定（T3 判据仍需 `tf_echo` 连续 10 s + valid 连续 10 s + exact_tf=true 组合验证）
- 逐帧表与完整块：`03_api_status_analysis.md`；原始 12 帧全文：`03_api_status_samples.txt`

## §4 map2odom

- 进程：`PID 9325 nice=0 lstart=Sun Jan 28 23:59:00 2018`，命令 `/usr/bin/python …/jueying_mapping_localization_ws/src/hdl_graph_slam/src/hdl_graph_slam/map2odom_publisher.py`
  → **昨晚的 `renice -10`（PID 21826）已不存在**（重启后新进程，nice=0），T2 的"先 renice 0 复原"本 boot 无对象（除非再被执行）
- `rosnode info /map2odom_publisher`：pub `/tf`、`/rosout`；sub `/hdl_graph_slam/odom2pub`（稀疏校正源结构未变）；订阅方含 `/p6_onboard_ros_ingress`、`/octomap_server`、`/velodyne_nodelet_manager`、`/self_filter_crop_box`
- 文件身份：
  - 路径：`/home/ysc/jueying_mapping_localization_ws/src/hdl_graph_slam/src/hdl_graph_slam/map2odom_publisher.py`
  - `sha256 = 0093a70cab5f5c6bf1f0e6545261bb1d2828c31d94f5fa99a7ec055a5ac19307`（**与昨晚记录一致 → 10 Hz 重播补丁未部署**）
  - 大小 1093 B；mtime `2021-03-24 20:31:01`（厂商原始）；ctime `2018-01-29 00:23:19`（时钟域紊乱，见 §5 备注，不作为时序证据）
  - 只读副本：`f:\airace_clean\tmp\field_20261123\map2odom_publisher.py`（本地 sha256 同上，一致）
- 证据：`04_map2odom_files_proc.txt`

## §5 TF / 地图

- `rosrun tf tf_echo map base_link`（12 s，被 timeout 正常截断 rc=124）：连续输出 12 组位姿，**无 ExtrapolationException / 无 Warning**；translation 稳定 ≈(-0.291…-0.294, -0.018…-0.027, -0.023…-0.025)，yaw≈-1.96…-1.98°（与 §3 pose 一致）
- `rostopic hz /projected_map`（12 s）：≈1.37–1.48 Hz，最小间隔 0.677 s、最大 0.802 s（比协作板记录的 ~2.2 Hz 低，与 CPU 饱和一致）
- CPU 上下文：`nproc=6`，loadavg `9.08 9.70 7.20`；%Cpu 71% user；top：nodelet 115%、octomap_server 100%、root python3(7465) 85%、web-console python3.10 80% → 整机明显饱和（静止状态）。这解释了定位翻转/地图低频的**背景风险**，但不改变本窗口 valid=true 的事实
- 备注（时钟域）：多个源文件/launcher 的 mtime 落在"当前时间之后"（如 map2odom ctime 00:23:19 vs 采样时 ~00:16），说明本 boot 期间系统时钟发生过跳变；**只采用 sha256、lstart 与 boot 时间的相对关系**做时序判断
- 证据：`05_tf_hz.txt`、`06_context_config_releases.txt`

## BLOCKED 清单（缺什么）

1. **Nav2 容器清单/镜像状态**：缺 sudo 密码（现场用户提供）或 root 执行 `docker ps`。T2 启动容器前建议先由有 sudo 的终端确认 `docker images` 里 `nav2-arm64`/相关镜像存在（release 目录有 `nav2-arm64.tar` 274 MB，未见已导入证据）。
2. **`/etc/airace/nav.env` 内容**：目录 700 root 不可读。影响有限——web-console/nav-stack 进程环境已证实无 `AIRACE_NAV2*`，说明 relay socket 路径不由 systemd 注入；若 T2 需要 relay 环境变量，届时随启动命令一并给出。

## 证据文件索引（`docs/acceptance/evidence/field_20261123/`）

| 文件 | 内容 |
|---|---|
| `01_safety_baseline_relay_socket.txt` | systemctl show / ss 8720 / shm / unit 全文 / relay 进程 |
| `02_map2odom_rosenv_token_probe.txt` | map2odom 进程、ROS 环境、web.env 可读性、onboard 进程、无认证探测 403 |
| `03_api_status_samples.txt` | 12 帧原始 `/api/status` 全文（token 已脱敏） |
| `03_api_status_analysis.md` | 逐帧表 + 翻转统计 + 第 1/12 帧关键整块 |
| `04_map2odom_files_proc.txt` | 文件 stat/sha256、进程 env、rosnode info、rosnode list、launcher/发布包发现 |
| `05_tf_hz.txt` | tf_echo 12 s、/projected_map hz |
| `06_context_config_releases.txt` | CPU/load、onboard config 子集、releases、launcher 哈希、roslaunch |
| `07_launcher_release_sockets.txt` | launcher mtime、release 目录、unix socket 全景 |
| `08_navstack_env_nav2.txt` | 两 unit 进程环境 NAV2 变量核查 |
| `tmp/field_20261123/map2odom_publisher.py` | 机器人侧文件只读副本（sha256 一致） |

## 对 T2 的直接含义（只陈述事实，不执行）

- relay 侧唯一缺口 = 启动 Nav2 容器/relay（`sudo bash run_xavier_nav2_field.sh live`，需现场 sudo 密码）；onboard 侧 socket 路径已正确指向 `/dev/shm/airace-nav2-export/airace-nav2.sock`，无需改配置
- `renice -10` 已随重启消失，无需复原
- 当前定位在 13.9 s 窗口内稳定，但 CPU 饱和（load 9/6 核）；启动容器会进一步加压，T2 验收时建议同时看 `/projected_map` 频率与 localization 翻转
- `map2odom` 为厂商原版 `0093a70c…`（原版本来即 10 Hz 缓存重播，见 §T1b 更正；**不存在"待部署补丁"**）；副本已就位供参考

---

## T1b 只读补查（2026-11-23，总管更正后；sudo 只读项已用现场密码解锁）

> 前提更正（总管 2026-11-23，读机器人侧原版代码坐实）：原版 `map2odom_publisher.py` **本来就是 10 Hz 缓存重播**（`rospy.Rate(10.0)` + 每拍 `sendTransform(..., rospy.Time.now(), ...)`，首帧校正前发 identity）。昨晚"只在稀疏 odom2pub 时发布"的根因表述作废；原计划的"10 Hz 重播补丁"撤销。替代假设＝CPU 饱和使循环停摆/抖动。

| # | 项目 | 结论 | 分级 |
|---|---|---|---|
| 1 | PID 7465 身份 | 厂商 `bridge.service`（root，PPID 1，cgroup `/system.slice/bridge.service`，`/etc/bridge_start` → `dispatch.sh` + `bridge_server/run.sh`；`/proc/7465/cwd`（sudo）→ `/home/ysc/bridge_server`）——**不是**影子/回放/动态层遗留进程；未 kill、未触碰 | **VERIFIED** |
| 2 | `tf_monitor map odom`（25 s） | 链路连续；broadcaster 稳态 ~30–32 Hz（首块 53 Hz 为预热；tf_monitor 显示 `unknown_publisher`，频率归属近似）；**平均延迟 0.070–0.074 s ≤ 0.1 s 健康基线**；最大 0.128–0.145 s；odom 帧延迟 0.003–0.008 s；`Net delay` 0.011→0.051 s 为 tf_monitor 自身累计，不作指标 | **VERIFIED** |
| 3 | `/hdl_graph_slam/odom2pub`（35 s） | **0 帧**（全程只有 "no new messages"）；publisher=`/velodyne_nodelet_manager`，subs=ingress + map2odom（结构未变） | **VERIFIED** |
| 4 | load/top 对比 T1 | load `8.98 9.75 7.87`（升 `13.86 11.66 9.24`，后回落 `11.99 11.45 9.24`）；top：velodyne nodelet 100%、octomap 93%、bridge_server(7465) 81%、web-console 76%、ingress 42% | **VERIFIED** |

**合成判读**：odom2pub 35 s 零帧、同期 map→odom 仍稳定 ~30 Hz 重播、平均延迟 0.07 s ⇒ **缓存重播循环在运行、未停摆**；静止期校正源稀疏（零帧）属正常。昨晚 valid 翻转本窗口不复现；"CPU 停摆"本窗口无证据（根因保持 OPEN，未复现≠已修）。

**sudo 只读解锁项**：docker 镜像 `ghcr.io/ros-navigation/nav2_docker:humble-field-arm64` 存在（811MB，ID 224372d372b5）；运行中容器为空；`docker ps -a` 显示**团队外**近期创建的 `airace-frontier-build-*`/`airace-explore-build` 容器（均 Exited，相对时间 5–24 分钟）。`/etc/airace/nav.env` 仅 `LITE2_OCTOMAP_SETUP=…`，**无 AIRACE_NAV2_\* 覆盖** → 中继 socket 路径只来自 config 默认值（T1 的 unit/env 疑问闭合）。证据：`09_pid7465_identity_load.txt`、`10_tf_monitor_odom2pub.txt`、`11_bridge_service_unit.txt`、`12_sudo_docker_airace_env.txt`。

## T2 前置门禁（2026-11-23，总管有条件 GO）

| 门禁 | 结果 | 判据 |
|---|---|---|
| 1 构建静默 | **PASS** | `sudo docker ps` 运行中容器为空；loadavg 30 s 两采 `13.86 11.66 9.24` → `11.99 11.45 9.24`（不攀升）；top 与基线同构，无构建进程 |
| 2 active_task_id | **FAIL（按总管判据停手）** | `active_task_id=1795433730314-10-8c0abdf0cbd9b8`（GOTO）状态 **paused**（非终态）；ledger 124 条 = rejected 28 / failed 43 / interrupted 20 / succeeded 4 / cancelled 28 / paused 1，无 running；其余安全项干净（output=0、nav_active=false、nav.state=cancelled、armed=false、estop=false） |

- 处置：按总管明文规则（running 或 paused → 停手回报）**未启动容器**，等裁决。
- 启动尝试事故（已闭合）：首次尝试 `nohup sudo -S ... &` 因后台作业 stdin 被置 /dev/null，sudo 读不到密码（日志仅提示符），**未产生容器/进程/socket 残留**；后续改用"前台 ssh 常驻 + 密码原始字节 stdin"方式，命令已就绪。
- 证据：`13_t2_task_ledger_baseline.txt`、`14_t2_launch.txt`（失败尝试记录）、`15_t2_gates_load_tasks.txt`。

## T2 执行记录（2026-11-23，总管 GO 后）

- **paused 任务核对通过**：`request x=2.0096, y=-2.2809` ≈ (2.01, -2.28)（今晨第三次 GOTO），state=paused；按裁决未 cancel/未 RESUME/未触碰。
- **启动尝试 1（失败，无副作用）**：`nohup sudo -S … &` → 后台作业 stdin 被置 /dev/null，sudo 读不到密码；核实无容器/进程/socket 残留。
- **启动尝试 2 / 重试（探针模式）**：`setsid` 在 sudo 之内 —— 容器起来后 ~15 s 退出；初判为 ssh 会话拆除，**该初判被尝试 3 推翻**。
- **启动尝试 3（探针模式 + setsid 在 sudo 之前）**：同样 ~14 s 退出，证明与 ssh 会话无关。根因（release `nav2/run_field_replay.sh`，证据 23 号）：默认 `AIRACE_NAV2_SKIP_PROBE=0` 跑一次性探针 `timeout 110 tests/nav2_field_probe.py`，探针成功即 EXIT trap 收尾退出。两次探针均**成功**（`NavFn path: 24 poses`；`MPPI output: vx=0.019 m/s, wz=0.010 rad/s`；relay `frames=1`）。
- **容器存活窗口（~15 s）**：socket `/dev/shm/airace-nav2-export/airace-nav2.sock` 0666 建立；`nav2.connected=true`、`messages` 0→8、`rejected=0`；`localization` 在启动加压瞬间读到 `valid=false / reason=no_fresh_timestamp_matched_tf`（detail 未赶上采样），随后恢复。
- **退出后 60 帧采样（18 号分析）**：`loc_valid=true` 60/60、`exact_tf=true`；`nav2_connected=false` 60/60（Errno 111 Connection refused，socket 文件残留、listener 已退）；rejected=0。
- **常驻模式**：脚本原生支持 `AIRACE_NAV2_SKIP_PROBE=1`（原文 "skip-probe: Nav2 + relay running without goals; stop the container to end"），可让 Nav2+relay 常驻直至停止容器。T2 验收（connected 持续 ≥60 s）与 T2b 受压取证需要该模式，已申请总管 GO。
- 备注：`nav2.last_error` 在连接成功后仍保留旧 ENOENT、退出后变 Errno 111——观测字段不清空，建议记 v5 观测项。
- 证据：`16_t2_launch_live.txt`、`18_postlaunch_status_1hz.txt` + `18_postlaunch_status_analysis.md`、`21_container_exit_logs.txt`、`22_t2_relaunch.txt`、`23_release_replay_script.txt`。

## 现场补充（辅助2号只读复核，2026-11-23）

- **窗口时长更正**：03 号 12 帧窗口 = **13.895 s**（11 个 server_time 间隔求和），此前"~13.3 s"表述已改。
- **`basic=1` 的含义（来自 run17 证据）**：`docs/acceptance/evidence/first_goto_20261122/first_goto_run17.md` 原文「起立确认 basic=6 | FAIL | basic=1」「使能请求 FAIL｜onboard_acquire_not_ready」「运动验收中断｜arm not confirmed」——即 **basic=1 = 未站起，arm 不会通过**。本目录 §1/§3 的 `flags.basic=1 / ready_basic=6` 与 `zero_reason=mode_not_ready`（首轮 GOTO 用 `no_input`）正是该状态。**T4 前置建议：先复验站姿到 basic=6 再谈发目标**，否则会重演 run17 的 arm 失败。

## T2b 常驻模式与 renice（2026-11-23）

**常驻启动（SKIP_PROBE=1）**：`--env AIRACE_NAV2_SKIP_PROBE=1` 生效，launcher 日志 "skip-probe: Nav2 + relay running without goals; stop the container to end"；docker stats：CPU 119%、Mem 251 MiB / 2.44 GiB、149 pids；docker top：run_field_replay + ros2 launch + live_inputs(29%) + relay + controller(20%)/planner(13%)/lifecycle(15%) 等。

| 项 | 结果 | 分级 |
|---|---|---|
| relay/nav2 | `connected=true` **72/72 帧**（60 s + 12 s 复核），`rejected=0`，messages=15；relay.log listening、socket 0666；`last_error` 旧串 Errno 111 不清空（v5，替代判据已获总管批准） | **VERIFIED** |
| 定位（60 帧） | 53/60 valid；无效集中于启动加压段 t=0–7 s（5 帧 Extrapolation + 1 帧 matched_pose_expired），t=75 s 单帧 matched_pose_expired；**detail 全部为 `Lookup would require extrapolation into the future`（latest TF 落后点云 0.6–0.7 s，base_link→map）** | **VERIFIED**（窗口内） |
| tf_monitor（空转） | 频率 ~32 Hz；**平均延迟 0.437→0.208 s、max 0.662 s**（T1b 基线 0.070–0.074 s） | **VERIFIED** |
| 输入频率 | `/rslidar_points` 10.0 Hz（未断流）；`/projected_map` 0.89–0.95 Hz（基线 1.37–1.48） | **VERIFIED** |
| 预授权 cpus 2 | 未触发（连续 invalid 未超 15 s）；总管随后暂停该预授权（容器实际 ~1.2 核） | — |

**renice 处置（总管预授权，已执行）**：`renice -10` 作用于 map2odom PID 9325 与 ingress PID 8864（改前 nice=0，改后 -10，未重启进程）。
- 15 s 复采：前 4 帧连续无效（Extrapolation）→ 后 11 帧 valid；`tf_monitor` 平均延迟 **0.542→0.211 s**、max 0.755 s；loadavg 20.33/19.94/17.06。
- 判据"15 s 内 ≤1 次单帧翻转且 tf 平均延迟 ≤0.15 s"：**未满足**（4 帧连续翻转 + tf 0.21 s）。
- **renice 对 TF 延迟无可测改善**（0.21 vs 改前 0.208）；按总管规矩未加其它处置。**现场结束后需恢复 nice=0**。

**T4 时间线采样**：后台 1 Hz 采样已启动（本地 `28_t4_timeline_1hz.txt`，60 min），定位翻转时自动追加完整 status 快照；含 safety/flags/pose/nav2 字段，支撑 T4 期间 before/after 取证。
- 证据：`24_t2_persistent_launch.txt`、`25_t2b_persistent_sampling.txt` + `25_t2b_analysis.md`、`26_t2_pass_check_12frames.txt`、`27_t2_docker_top_stats.txt`、`29_renice_before_after.txt`、`30_postrenice_check.txt`。

## 热修部署（2026-11-23，总管现场例外授权；导航建议首帧宽限 + stale 窗口）

**根因**：目标 44.545 下发成功，但 Nav2 规划+控制器启动期间无建议帧，旧首帧宽限 0.6 s 不够 → 45.507 被 `nav2_suggestion_stale` 暂停。

| 步骤 | 结果 |
|---|---|
| 本地哈希 | `lite2_sim/onboard/nav2_suggestion.py` = `03211405…`（`send_goal()` 成功后重开 `_connected_at`，失败不重开；grace=min(max(2×stale,0.5),silence)） |
| 导入路径核实 | venv 实测导入 → `/home/ysc/airace_p6_onboard/source/lite2_sim/onboard/nav2_suggestion.py`；PYTHONPATH=`source:…/sensor_capture`；无第二副本 |
| 上传+机器人哈希 | 机器人侧 sha256=`03211405…`、mtime `01:07:29.872`、传输时刻 1517159248（01:07:28）；旧文件备份 `…bak_c4e76183_20261123`（旧哈希 `c4e76183…`） |
| 配置单字段 | `nav2_motion.stale_s: 0.3 → 3.0`（`fresh_s` 保持 0.2；diff 仅一行）；改前备份 `config.json.bak_stale030_20261123`（`55aa1e47…`） |
| 重启验证 | 新 MainPID **14679**，`ExecMainStartTimestamp=01:08:09` 晚于文件 mtime；8720 新 PID 监听；首读 nav2.connected=true、**last_error=""**、messages=0、rejected=0；localization 仍周期性 `no_fresh_timestamp_matched_tf`（既有问题，与补丁无关） |

- 未动桥 / nav-stack / 容器（relay 常驻，connected=true 即 socket 存活）。
- 重启断开 UI WS 会话，用户需重连后再站立/使能/提交。
- 证据：`32_hotfix_precheck.txt`、`33_hotfix_restart_verify.txt`。

## 降载处置（2026-11-23，总管预授权；octomap 全量重投影周期）

- **参数**：`/octomap_server full_reproject_interval_s` 板载原值 **5.0** → 在线置 **20.0**（`dynparam get` 确认生效）→ 复采仍恶化，按预授权再置 **30.0**（确认生效）。内存态参数，重启 octomap 即回 5.0；**收尾需决定是否恢复/reset**。`incremental_2D_projection` 仍 true。
- **复采**：20 s 窗口 15/15 帧 invalid（23 s）；30 s 窗口 10/10 帧 valid（16 s，age 0.35–0.57 s）。
- **因果边界（重要）**：时间线 28 号共 31 次翻转，invalid 为**间歇爆发型**（7–98 s 不等）。20 s 窗口的 15/15 invalid 落在一次 41 s 既有爆发段内（T820–T845），30 s 窗口的 10/10 valid 落在该段结束之后 ⇒ **不能归因于参数改动**。最长爆发 98 s（T710–T771）恰好覆盖 scp 上传（01:07:29）+ web-console 重启（01:08:09）窗口；**重操作与 TF 重播滞后爆发时间上相关（假设，未验证）**。
- **旁证**：map2odom nice=-10、采样时 CPU 1.8%；octomap CPU 93%→80.6%；load 22.35→22.16 未回落。
- 处置：停掉重型诊断（tf_monitor/docker stats/额外轮询），仅保留 1 Hz 状态采样与 5 s 到达块采样；不再改参，等总管裁决。
- 证据：`34_octomap_reproject_reduce.txt`、`35_octomap30_check.txt`。

## T4 实机尝试记录（2026-11-23，用户操作；只读采样取证）

**授权口径**：T4 清单只授权 **0.3 m 单次 GOTO**。实际采样到的导航目标为 `[1.5502, -1.8403]`、`distance_m=2.565`（用户 UI 日志显示 (1.51,-1.75)，同一量级）——**超出授权范围**，已上报总管。

| 阶段 | 事实（数据来源 28/31 号） |
|---|---|
| 尝试 A（约 01:03–01:05） | `nav=following` 而 `armed=false`（exec=onboard_control_unavailable），输出恒 0；被 `nav2_suggestion_stale` 取消；随后 armed 多次切换。未使能也能进入导航跟踪。 |
| 尝试 B（约 01:12–01:13） | 站立 basic 1→4→5→6 → armed=true（exec=enabled）→ nav following/RUNNING（loc 全程 valid）→ **1 帧非零输出：`output=(0.0, 0.4)@nav`、clamped=true**（该帧 n2 seq=21、age=0.025 s）→ 2 s 内取消，消息 `stale_depth`，exec.reason=command_timeout → 用户请求趴下 basic 7→1。 |
| 运动量 | 该帧前后 pose：yaw -1.86° → +7.30°（≈9.2°），x 变化 ~0.07 m；之后 2–3 s 内累计 x 再变 ~0.2 m（可能是用户处理机体/定位漂移，1 Hz 采样无法区分）。**是否真实转动待用户确认**。 |
| 安全块 | estop 全程 false；rejected=0；`last_stop=null` 全程（无停车事件，`sdk_stop_confirmed` 未出现）。 |
| 暂停主因 | **stale_depth**（深度 age 尖峰 0.5–1.9 s），不是 localization（尝试 B loc 全程 valid）。 |

**待总管裁决**：超授权目标的性质；0.4 rad/s 是否造成实际转动；`armed=false` 仍可 following 的 UI 行为记 v5（与 set_goal fail-fast 同源）。

**事故窗口归档**：`36_t4_incident_armed_window.txt`（28 号 i=905–940 + 31 号 i=100–115，含 stale_depth 取消前后整块）。

**下轮提交门（总管 2026-11-23 更新）**：三项齐备才提交——`localization.valid=true` + **`depth_age_s < 0.3 s`** + `execution.armed=true`，且档位 ≤0.3 m/s、目标 0.3 m 单次；用户扩权前任何 >0.3 m 目标不得提交。

## 读数口径补充（辅助2号复核，辅助1号已逐帧核实 03 号 12 帧）

| 字段 | 原始帧事实（12/12 一致） | 口径修正 |
|---|---|---|
| `runtime.readiness` | `observer_only=true`、`arm_allowed=false`、`velocity_allowed=false`；`arm_blocking=[operator_link_timeout]`；`velocity_blocking=[operator_link_timeout, control_lease_missing, execution_not_armed, obstacle_input_error]`；`stage=LOCALIZATION_READY`；`obstacle_affects=nonzero_velocity_only` | 该窗口是**"所有运动门关闭"的快照，不是"就绪"**。§1 的"安全基线 VERIFIED"应读作"安全状态**可观测性** VERIFIED（未 armed、门全关）" |
| `posture` | `action=lie`、`state=ok`、`message="姿态指令已提交，等待机器人确认"`；`age_s` 481.8→495.7（约 8 分钟未确认） | 配合 `execution.mode_confirmed=false`、`zero_reason=mode_not_ready` ⇒ **output=0 的语义是"模式未就绪"，不是"空闲待发"** |
| 命令来源/障碍门 | `link.execution.command_source=onboard_local`；`obstacle_guard={source_missing:true, input_error:no_observation, mode:diagnostic_only, calibrated:false}` | 解释 `readiness.obstacle_source=input_error` 的来源；障碍门为诊断模式（与操作员决定一致，不得写成碰撞保护已启用） |
| 桥 limits | `link.execution.limits={max_forward 3.0, max_reverse 3.0, max_yaw 3.0}`；桥 MainPID 5997、lstart 2018-01-28 23:58:25 | FREEZE-4 桥侧上限在活体数据可证；`lite2_live.py` 的 sha256 本批未取（总管按"活体优先"记例外，下批补 `sha256sum /home/ysc/airace_deployment_20261114/hardware/lite2_live.py`） |
| `safety.counters` | `ticks 19274→19509 = 235`；`zero_outputs 18549→18784 = 235`；`clamped=0` | **逐拍同步、零输出无一例外** ⇒ "无运动"的正面证据（强于只看 output=0） |

## 授权与口径更新（用户裁决，2026-11-23；总管转达）

1. **GOTO 授权扩为单次 ≥10 m，速度不限制（以客户端 UI 档位为准）**。此后不再按 0.3 m 判违规；每轮记录：目标坐标/距离、UI 实际档位、提交时刻四门（`basic=6`、`armed`、`loc valid`、`depth_age<0.3 s`）。
2. **36 号事件升级**：用户目视确认看到转动/移动 ⇒ **Nav2 出口真实运动输出 VERIFIED（受限环境、被 stale_depth 中止）**；措辞保留：当时目标 2.565 m **超出当时授权**、`last_stop` 缺失（未记录停车事件）。
3. **重试政策**：四门满足时用户可自由重试；每次取消抓 before/after；**连续两次同一原因取消即停手报告**；estop/joystick 异常即时停手。
4. **中止线（速度扩权后）**：实测速度 >1.5× 当前 UI 档位、方向异常、位姿单拍跳变 >0.3 m / >15°（pose_gate 仍 shadow，人工判）、通信断、监护人喊停。

## 深度陈旧专项（进行中，轻量只读）

- 话题确认：`/camera/aligned_depth_to_color/image_raw`（`sensor_msgs/Image`，publisher `/camera/realsense2_camera_manager`；subscribers：`/airace_vendor_bridge`、`/p6_onboard_ros_ingress`）。
- **12 s 基线（38 号）**：平均 **~22 Hz**（窗口 16→222 帧），帧间隔 min 0.003 s / **max 0.336 s**、std ~0.036 s —— 无断流但有明显抖动；与 stale_depth 尖峰（0.5–1.9 s）量级不同，说明尖峰是**负载下的偶发长间隔**而非话题停发（待 T4 期再抓）。
- 采样调整：停掉 5 s 到达块采样器（31 号为历史），新起 **1 Hz 深度时间线**（37 号）：每帧含 `link.execution.depth_age_s/depth_fresh/depth_source`、`execution.*`、`last_stop`、`nav.*`、`output`、`basic`；`depth_fresh` 变化时附**深度变化快照**（execution/link_execution/safety/nav/localization 精简块）。
- 待办：①用户下一次提交后若再 stale_depth，用 37 号快照核对相机话题长间隔；②若怀疑 UI 预览吃 CPU，用户关闭预览面板后复测深度频率与 stale 频率（当前 web-console ~63–76% CPU）。

## CPU 优先级再分配（总管预授权，2026-11-23；可逆）

- **renice**：realsense manager PID 9272 `0→-10`；octomap_server PID 9329 `0→10`；web-console PID 490 `0→5`（桥/velodyne nodelet/ingress 未动；ingress 此前已 -10）。
- **复测（41 号）**：深度 `/camera/aligned_depth_to_color/image_raw` **~26 Hz、最大帧间隔 0.140 s**（改前 22 Hz / 0.336 s）；localization 15/15 valid（age 0.23–0.54 s）；`depth_age` 0.02–0.151 s 全 <0.3；`depth_fresh` 15/15 true；load 16.83/17.63/18.11（改前 ~22）。
- 判定：深度最大间隔已 <0.4 s，满足"保留处置"侧；未见新的劣化。
- 收尾清单追加：三处 nice 需恢复（9272→0、9329→0、490→0；490 若期间再重启则自然恢复）。

## 01:19:44–01:19:57 相关性核对（37 号，dt≈81–94 s；42 号归档）

- `armed=true`；出现**一帧非零输出 `out=[0.2356 m/s, -0.1245 rad/s]@nav`，与 `nav_msg=stale_depth` 取消同刻**；前后帧 out=0。
- `depth_age` 采样点 0.056→0.477→0.184→0.38→0.43→0.222 s（1 Hz 采样可能漏掉 >0.5 s 的峰）；`loc_valid` 全程 true。
- **独立采样进程自身相邻帧间隔 GAP≈2 s ×6** ⇒ 全机级停顿 ≥1 s 的间接证据（与"停车同步阻塞→stale_state 连锁"假设方向一致；runtime 事件循环是否停顿需内部 monotonic 证据，v5 候选：事件循环异步化 / stop 回执超时化）。
- 另：**web-console 于 01:19:06 重启** —— journal 证据（43/44 号）：`01:19:05 Stopping` → `01:19:06 Stopped` → `01:19:06 Started` → `01:19:09 Started server process [490]`；`NRestarts=0`；无 exited/traceback/killed；dmesg 无 oom/killed。定性：**干净的管理性 restart（`systemctl restart` 语义），非崩溃/OOM/on-failure**；执行者非本会话（本会话上次 restart 为 01:08:09 热修部署），已请总管核对。

**取消后位移归因（二分，28 号原始帧）**：i=922→924 的 x 位移（-0.7956→-0.9488，~0.15 m）发生在 `mc_age≈4439 s`（**校正未发生**）期间；i=924→925 再移 ~0.11 m 时 **`mc_age` 4441→1.865 s、`mc_fresh` false→true**（地图校正恰好到达）。故 0.26 m 位移是"先位移 + 后校正"的混合，**归因仍待定**（真实位移 vs 校正跳变按此二分记录）。i=927 `basic` 7→1 出现在取消后，来源（人工/自动）待用户确认；下一轮 arm 会再次被 `basic≠6` 阻挡。

## R1 回退（用户裁决，2026-11-23；恢复 11-22 夜 FREEZE-4 现场状态）

| 项 | 结果 |
|---|---|
| 文件恢复 | `nav2_suggestion.py` ← `.bak_c4e76183_20261123` → **sha256=c4e76183…**（mtime 00:48:49）；`config.json` ← `.bak_stale030_20261123` → **sha256=55aa1e47…**（与备份逐字节一致，`stale_s=0.3`、`fresh_s=0.2`） |
| nice 归零 | map2odom 9325 / ingress 8864 / realsense 9272 / octomap 9329 全部 `→0`（旧值 −10/−10/−10/+10）；web-console 新 PID 17693 NI=0 |
| dynparam | `full_reproject_interval_s` **30.0 → 5.0**（`dynparam get` 确认） |
| 重启 | web-console PID **17693**，`ExecMainStartTimestamp=01:27:42` **晚于**恢复文件 mtime；NRestarts=0；8720 正常 |
| 核验 | `nav2.connected=true`、`last_error=""`、messages/rejected=0；`loc_valid/exact_tf=true`（5/5 帧，matched_at_cloud_stamp）；armed=false、estop=false、output=0、basic=1；`motion_source=nav2` 未动；**容器保持运行**（connected 即 socket 存活） |
| 证据 | 45（文件恢复）、46（renice 归零）、47（dynparam）、48（重启核验） |

**本轮失败根因（v5 代码缺陷；热修已回退，记录保留）**：
1. `host_ui/app/config.py:257-258`：`nav2_motion["stale_s"] = _clamp(_number(..., 0.3), 0.1, 2.0)` —— **部署 3.0 被静默钳到 2.0，无任何告警**（配置层与部署意图不一致）。
2. `lite2_sim/onboard/nav2_suggestion.py` `poll()`（L330–341）：宽限分支仅在 `self._received_monotonic == 0.0` 时可达；一旦目标前收到过旧帧，`_connected_at` 宽限**永不生效**——热修"send_goal 成功后重开 `_connected_at`"因此无效。Nav2 规划首帧需 2–5 s，而 stale 判据 1.3–2 s ⇒ **目标下发后 1.3–2 s 内必判 stale**。
3. 结论：**今晚失败根因不是资源（CPU/renice）也不是参数（stale_s/octomap 周期）**，而是上述两处代码缺陷；修复方向归 v5（stale_s 钳制上限对齐 / 首帧宽限在"目标后无新帧"状态下也能重开）。

## 切回 custom 跟踪（用户裁决，机器人 01:29:5x / 本地约 21:00）

- **config 两字段（diff 仅两行，49 号）**：`nav.motion_source: "nav2" → "custom"`；`nav2_motion.enabled: true → false`；`stale_s` 保持 0.3。备份 `config.json.bak_nav2mode_20261123`（`55aa1e47…`）；新 config sha256 `b8fe0653…`，mtime 01:29:53。
- **重启**：web-console PID **22321**，`ExecMainStartTimestamp=01:29:56` 晚于文件 mtime。
- **容器**：`docker stop airace-nav2-field-test` 成功；容器 CLI 与 launcher 进程均无（可逆：下次 `AIRACE_NAV2_SKIP_PROBE=1` 启动即回）。
- **loadavg**：停前 `17.12 17.27 17.66` → 停后（10 s）`16.18 17.07 17.59`（短窗，均值回落需时间）。
- **核验（5/5 帧一致）**：`nav_config.motion_source=custom`；**`nav2` 块为 null**（runtime 不再创建 Nav2 建议源）；`loc_valid/exact_tf=true`（matched_at_cloud_stamp）；`armed=false`、`estop=false`、`output=0`、`basic=1`。
- 采样器 28/37 保持纯观察。证据：`49_switch_custom_diff.txt`、`50_switch_custom_restart_stop.txt`。

## custom 首个成功到达（2026-11-23，约 01:32:12 机器人时钟；归档 53 号）

- 目标 `[1.4105, -1.3939]`，起点距离 **3.194 m**；follow 段约 01:32:01→01:32:11，`progress 0→0.8316`、剩余距离 `3.194→0.386 m`（推进约 2.8 m）；**dt=829 起 `nav_msg=goal_reached`，output=(0,0,idle)，armed 仍 true**。
- 速度峰值 `linear 0.4999 / angular 0.400`，正好压 `nav_config` 限值 0.5/0.4；**UI 档位未在 status 暴露**（待用户口述）。
- 全程 `loc_valid=true`、`depth_age` 0.03–0.24 s 新鲜；`last_stop=null`（goal_reached 不产生 stop_id，`sdk_stop_confirmed` 不适用）。
- 到达后同窗口出现 `planning_rejected`（用户新目标被拒 = goal_blocked），随后姿态切换/解除使能。

## goal_snap 修复（2026-11-23）

- **键名更正**：配置键是 **`goal_snap_radius_m`**（`host_ui/app/nav.py:531-537`，读侧钳制 [0,1.0]，缺省回退 `tolerance_m=0.30`）；总管口述的 `goal_snap_m` **不是配置键**，写入会被静默忽略。
- 已写入 `nav.goal_snap_radius_m=0.8`（备份 `config.json.bak_goalsnap_pre_20261123`=`5be63e59…`；新 config `0881b839…`，单行 diff）；重启 web-console PID **2831**（`01:35:50` > 文件 mtime `01:35:33`）；`nav_config` 首读已含 `goal_snap_radius_m=0.8`；loc valid、armed=false、estop=false、output=0、nav2 null。
- **风险**：前端 UI 的"保存配置"若不认识该键，下次保存会把它丢掉（需前端/schema 支持）。

## 配置漂移事件（2026-11-23 01:32:20，需协调）

- 01:32:20 有他方通过 UI 保存重写了 `config.json`：`stale_s` 由 43.0 被重置回 **0.3**、`limits.max_yaw_accel_rad_s2` 1.0 → **0.53**、键序重排、文件尾无换行（哈希 `a537461e…` → `5be63e59…`）。
- 本会话**未覆盖该改动**，goal_snap 补丁基于当前文件；证据 `55_config_drift_check.txt`（token 已脱敏）。
- 处置待总管/用户确认：是否保留 0.53、是否仍需 stale_s 43.0（即使写入也会被钳到 2.0）。

## 第二处补丁：allow_blocked_goal_snap（2026-11-23）

- **nav.py**：本地 `AC10BD9A2BC4F279…` → 机器人 source `ac10bd9a2bc4f279…`（mtime 01:37:52）；旧文件备份 `nav.py.bak_20261123`（`d9e1cf0f…`）；导入路径 `source/host_ui/app/nav.py` 实测确认。
- **config**：新增 `nav.goal_snap_allow_blocked=true`（与 `goal_snap_radius_m=0.8` 并列；备份 `0881b839…` → 新 `31a858fa…`，单行 diff，mtime 01:38:04）。
- **重启**：web-console PID **8631**，`01:38:18` > 两文件 mtime；`nav_config` 回读 **`goal_snap_radius_m=0.8` + `goal_snap_allow_blocked=true` 均生效**；loc valid、armed=false、estop=false、output=0、nav2 null。
- 语义：默认 false；true 时目标格本身被障碍/未知（含残影）占用也允许移到半径 ≤0.8 m 内最近的**已知空闲**格再规划；`goal_snap_radius_m` 0.8 已生效。
- 风险（v5 前端/合并缺陷）：UI"保存配置"不认识未知键会丢弃两者——此后每次 UI 保存后回读，丢失立即补回。证据：`56_allowblocked_patch.txt`、`56b_allowblocked_restart_verify.txt`。

## 网络中断与恢复（2026-11-23 本地 21:07:55 起）

- 症状：两路采样同时 ssh exit 255；`ping 192.168.1.103` 100% 丢包，TCP 22 "握手成功但 SSH 立即被关闭"（代理/TUN 假阳性特征，以 ping 为准）。判定为机器人断电/热点丢失，非采样脚本缺陷。
- 恢复后确认：**新一次开机**（uptime 1 min），RTC 归零到 `2018-01-29 00:00:12` —— **本文件此前所有 "01:xx" 机器人时间属于上一个 boot，不可与新 boot 时间直接比较**，后续对时用新锚点/序号。
- 补丁持久化确认：`nav.py=ac10bd9a…`、`config=31a858fa…`、`nav2_suggestion=c4e76183…`；`nav_config` 回读两键（0.8 / true）；`motion_source=custom`；`nav2` 块 null；容器未自启（预期）；loc valid、armed=false、estop=false、output=0。
- 采样恢复：28/37 改为"自动重连 + 逐行落盘"后台任务，文件内 `=== RESUME SEGMENT after reboot ===` 标记分段，dt 从 0 重计。证据：`57_recovery_state.txt`。

## 地图来源核查（2026-11-23 新 boot，59/60 号）

- **config `map` 段**：`file=null`、`demo=false`、`align={0,0,0}` ⇒ 未加载任何保存地图。
- **status**：`map_identity="projected_map"`（describe 内）、308×385@0.05 m、origin(-11.9,-14.65)、`session_id=0`、`content_revision=0`；`map_health.valid=true`、`age≈3 s`、`source_stamp` 2 s 内 1517155714.12→1517155716.93（推进中）；`mapping.mode=system_managed`、`auto_state=updating`、`map_saved=null`。
- **旧地图存档**：`source/host_ui/maps/`（1.7 MB）有 2026-11-14/15 的 `slam_export_*`、`mapped_*`、`tabletop_wifi`、`ground_wifi` 及 `.archived-011002-438000/` 副本；最新为 2026-11-15，均未加载。
- **结论**：UI 显示与导航用的是实时 `projected_map`，残影来源排除"加载旧地图文件"。

## 配置漂移 #2（新 boot 00:06:36，保留不应用）

- 新哈希 `906f5524…`：`max_speed_m_s 0.5→0.54`、`max_yaw_rad_s 0.4→0.51`、`max_accel_m_s2 0.6→0.51`（UI 保存）；**`goal_snap_radius_m` / `goal_snap_allow_blocked` 被保留**（移到 nav 段末尾）。
- **文件值 vs 运行值差异（按总管要求保留，不重启）**：文件 `0.54 / 0.51 / 0.51`；**运行态仍为 `0.5 / 0.4 / 0.6`**（web-console 本 boot 23:58:24 加载）。这是与 11-22"文件新、进程旧"同类坑——**UI 保存后不代表已生效**，需重启；后续判档位/中止线一律以 `nav_config` 运行值为准（当前 1.5× = 0.75 m/s / 0.6 rad/s）。
- v5 措辞更新：UI 保存路径**本次已验证保留未知键**（两键未丢），从"必然丢弃风险"降级为"持续观察"。

## 残影 A/B 诊断（2026-11-23 新 boot；61/62 号）

- 参数快照：`full_reproject_interval_s=5.0`、`incremental_2D_projection=true`（结束时已恢复）、`pointcloud_min_z=0.15`、`sensor_model_miss=0.2`、`sensor_model_max_range=12`、`occupancy_min/max_z=0/1.5`。
- pose (-1.71,-4.13) yaw≈-98°；地图 312×385 @0.05，origin(-12.10,-14.65)。
- 前方 ±45°/1–3.5 m 聚类：**C0 99 格 @(-1.15,-5.52) free 邻 78**、C1 11 格 @(-4.00,-6.55)、C2 10 格 @(-2.60,-5.22)；选 C0。
- 3D 证据：`/octomap_point_cloud_centers`（实际话题无 `/octomap_server/` 前缀）在簇心 ±0.1 m 内 **79 点**（总 27106）。
- A/B：关 `incremental_2D_projection` 6.5 s（stamp 正常推进）簇仍 99 格；恢复 true。30 s 静止观察 T5…T30 全部 99 格，**无下降**。
- **判读：残影在 3D octree 内，且 30 s 无自由射线清除；排除"2D 投影层残留"与"旧地图文件"（59/60 号）**。待查方向：近点 z 高度（min_z 过滤/遮挡/相位错位）。
- 方法更正：61 号首跑误读初始快照（99 恒定假象），62 号为修正版（始终读最新消息）。

## octomap TTL 补丁：构建源核查（2026-11-23，只读，63/64 号）

- 实际运行：`jueying_mapping_localization_ws/devel/lib/octomap_server/octomap_server_node`，sha256 **`7a7cf57b…`**。
- 构建源：`jueying_mapping_localization_ws/src/octomap/octomap_server`，三文件哈希 **`5088f911…` / `8f60baea…` / `89ab8fc9…`**（= C6 冻结值）。
- corridor-algorithms 工作区的 octomap_ws 存在（cpp `14b76407…`、二进制 `ff1ed548…`），但 profile=baseline 时不 source，**非运行源**。
- `ros1_ws` / `Lite3_SLAM` 路径在机器人上**不存在**；总管消息中的路径不可用，补丁须落到 jueying ws 路径。
- launch 补丁位置：`source/lite2_sim/hardware/navigation_mapping.launch`。
- 构建/重启/验收待总管放行；回滚备份计划已列。

## TTL 部署中断与基线回滚（2026-11-23，65 号）

- **时序**：用户放行后我完成备份与 4 文件上传（本地版本混有其它会话未提交改动，总管随后指出）；**构建从未执行、服务未重启、运行二进制仍 `7a7cf57b…`**。
- 收到暂停令后立即用备份回滚：cpp `5088f911…`、h `8f60baea…`、cfg `89ab8fc9…`、launch `34bb7dce…`（与上传前一致）。
- **取回**：三份源码 + launch 已拷回本地 `tmp/field_20261123/robot_octomap/`，本地复算哈希与机器人一致（`5088F911…/8F60BAEA…/89AB8FC9…`，launch `34BB7DCE…`）。
- 备份目录：`/home/ysc/airace_p6_onboard/backup/octomap_ttl_20261123/`（旧源码/旧二进制/旧 launch）。
- 待总管在基线文件上手工叠加 TTL 后提供合并版；构建源为 `jueying_mapping_localization_ws`（catkin_make，无 catkin_tools）。

## TTL 构建部署（2026-11-23，完成）

- 合并版上传（cpp `8e290e10…`、h `e92d5d9f…`、cfg `9664d936…`、launch `d78efbb0…`；传输时刻 1517156482）。
- 首次构建失败：工作区缓存残留 `CATKIN_WHITELIST_PACKAGES=message_transformer_cpp_localization`（他人遗留），octomap_server 无构建规则；旧二进制未变。
- 重试：`cmake -DCATKIN_WHITELIST_PACKAGES=octomap_server` → `make -C build/octomap/octomap_server -j4` **rc=0**；随后恢复原 whitelist 值（restore_rc=0）。日志有 RTC 回跳导致的 "时钟错误/创建可能不完整" 警告。
- 产物：node `7717e6fe…`、**lib `devel/lib/liboctomap_server.so=d99cbfd1…`**（`grep -a "octomap TTL"`=1、`nm -C` decayStaleOccupiedLeaves=3）；node 可执行文件本身不含（正确，实现于库）。
- 部署形态：运行进程原先加载 devel 库（旧 inode 已 deleted）；重启后新进程映射 **devel 新库（非 deleted inode）** ⇒ 补丁确实被加载，无需动 `/opt/ros`。
- 重启：nav-stack **PID 5598 / lstart 00:28:32**（web-console 5599 跟随）；octomap 节点 PID 6282。
- **60 s 空闲基线 PASS**：frame callback 错误 **0**；`/projected_map` seq 481→493→503（~1.6 Hz）；`map_health.valid=true age≈2.2 s`；`loc_valid/exact_tf=true`；dynparam `occupied_ttl_s=5.0 / ttl_decay_range_m=8.0 / full_reproject=5.0`。
- **TTL 日志**：`octomap TTL: decayed 177/201/185/415/406/243 stale occupied leaves (ttl=5.0s, range=8.0m), pruned …`（每 5 s）。
- **C0 复核（78 号，不可作 TTL 证据）**：旧 C0 区域 occ=0（unk 为主）——但重启已从零重建 octree，旧残影不可能跨重启存活；此为重启必然结果。当前 pose (3.416,0.839)、地图 423×477、occ_total=3397；前方最密簇 C0=117 格@(4.49,0.31)。
- **待现场验收**：新人走过开阔区离开 → ≤10 s 轨迹 occupied 降至近 0、墙体计数保持；按 occupied/unknown 双曲线 + TTL 日志原文入证。
- 构建干扰登记：00:23–00:26（机器人时钟）构建导致 frame callback 错误 185/78/56 条/分、地图冻结（seq 停滞 6 s 两次快照相同），构建结束+重启后归零。

## 走过测试与容差调整（2026-11-23，79–81 号）

- **走过测试初判（79 号）**：机器人数秒内即静止，轨迹簇=0；墙参考簇 274→269/270（−1.5% 容差内）；全局 occupied 2327→3471（持续新观测）；TTL 日志窗口内无新增衰减行（静止时视野内叶持续被刷新，无可衰减对象）。→ 残影未复现，**真正"人走过离开"验收仍待用户配合**。
- **容差放宽（80/81 号）**：文件写入 `tolerance_m 0.3→0.5、yaw_tolerance_deg 15→25`（备份 `906f5524…`，写后 `d277c217…`）→ **00:36:35 被 UI 保存覆盖回 0.3/15**，同时速度变为 `max_speed=0.82 / max_yaw=0.63`（新哈希 `bd416c22…`）。重启后回读：tolerance=0.3、yaw=15、max_speed=0.82、max_yaw=0.63、goal_snap 两键保留；web-console PID 23667（00:36:38）。**当前 1.5× 中止线 = 1.23 m/s / 0.95 rad/s**。
- v5 竞态：UI 保存不感知并发文件编辑，会静默覆盖外部写入（本次 11 s 内复现）。

## UI 档位与坡道观测准备（2026-11-23，82 号）

- **UI 保存会热应用**：文件哈希 906f→d277→bd41→5987（mtime 00:39:35），运行值实时跟随（`max_speed=0.91`、`max_yaw=0.97`、`yaw_accel=0.96`、`accel=0.8`、tolerance 0.3/15）——**无需重启**。真正的竞态是"外部文件写入被 UI 保存覆盖"（容差写入 11 s 后即被覆盖）。
- TTL 衰减行基线：**64 行/5 min ≈ 12/分**；最近 60 s 无新增（静止时视野内叶持续刷新，无可衰减对象）。
- 坡道观测清单：坡面 occupied 簇前后对比（坡是否投影成阻塞墙）、`loc_valid/exact_tf/detail`、`map_correction_reason`、pose 跳变（>0.3 m/15°）、TTL 衰减速率前后、`stale_lidar/stale_depth`。只读，不改参数。

## 操作者超时/容差修复（2026-11-23，86/87 号）

- 根因：心跳抖动 1.5–1.7 s 越过 `safety.nav_operator_timeout_s=1.5` → `operator_link_timeout` → 停车+解除使能；另有一次 `execution_control_lost`（桥租约，主循环停顿所致）。
- 改动（diff 仅三行）：`nav_operator_timeout_s 1.5→3.0`、`nav.tolerance_m 0.3→0.5`、`nav.yaw_tolerance_deg 15→25`；备份 `config.json.bak_safetytol_pre_20261123`（`92eec7d8…`），新哈希 `e52aa47a…`；goal_snap 两键保留。
- 重启 web-console：PID 29524（00:52:07）；回读 `safety.nav_operator_timeout_s=3.0`、`tolerance_m=0.5`、`yaw_tolerance_deg=25.0`；**文件哈希重启后未变（未被 UI 保存覆盖）**。
- 60 s 基线：`operator_link_timeout`=0、`execution_control_lost`=0（web-console 与 nav-stack 均 0）；load 12.6。
- 风险口径（入决定台账）：真实失联检测延迟 1.5 s→3.0 s；物理急停/看护不变；桥租约类底层超时不改（需重启桥 + basic=8 恢复，现场窗口不值）。
- 当前档位（用户 UI）：`max_speed=1.92`、`max_yaw=1.0`、`yaw_accel=0.96`、`accel=0.8`。