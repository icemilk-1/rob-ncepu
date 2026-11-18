# P6-NAV-REAL 现场状态核查

## Xavier 重启后的复测

- 本机墙钟已进入 2026-11-18，时钟服务仍报告未同步。重启前曾观测到当前日期的点云与 2018 年图修正同时存在。机载入口已部署时钟跳变门禁，比较相邻的 ROS 和单调时钟采样，跳变后旧图修正保持失效，直至收到新的原始修正。重启后原始图修正与点云均位于新时间域；提交影子试验前实测点云时间戳对应的 TF 查询成功，定位采集龄约 94 ms。后续采样仍出现间歇性 `localization_invalid`，稳定性待验证。
- 重启后恢复机载 runtime、ROS ingress、单个 LiDAR 驱动和 mapping。首个影子 GOTO 因深度话题无发布者被 `stale_depth` 拒绝；使用原有 RealSense 驱动恢复深度输入后再次提交，进入真实地图规划并返回 `shared_core:start_blocked`。
- 本次失败回执携带实际规划地图的 SHA-256 `23fb490b4873bf7f61dd710d546876486890bc411b5cb7ecf35a54718ee35996`、原始地图时间戳 `1795009891.007162` 和起点 `[81,265]`。起点原始值为 0。现有 0.45 m 禁行膨胀范围内有 12 个未知格和 2 个占据格，最近未知格中心距机器人位姿约 0.176 m。占据来源和未知格成因仍需从同步点云和现场物体核对。该结果比重启前的事后快照更直接。
- 复测的 199 条候选均为零，265 条执行反馈均为 `disarmed`、`basic=1`、`sent=[0,0]`。复测前后 `/airace/cmd_vel` 均无发布者，任务 ledger 为空。定向离线回归 102 项通过。
- 机载回执和执行反馈见 `shadow_trial_post_reboot_depth.json`，缺深度时的试验见 `shadow_trial_post_reboot.json`，入口采样见 `ingress_post_reboot.json`。

## 重启前的观测

检查时间为 2026-11-18，Xavier 本机时钟仍显示 2018-01-29，且 systemd 报告时钟未同步。ROS 点云、里程计和 TF 查询在机载 ROS 时间域内完成，本轮测得的帧年龄不依赖 Windows/Xavier 墙钟直接相减。

## 当前运行状态

- Xavier 上运行 `lite2_sim.onboard.runtime_node` 和 `onboard_ros_ingress.py`，使用本轮隔离目录 `/home/ysc/airace_p6_nav_real_20261118`。
- `/projected_map` 持续更新，约 121 x 438、5 cm 栅格。此前 45 秒采样内，33 张地图的中位发布帧龄约 0.71 秒，内容校验值均不同。
- `/rslidar_points` 和 `/odom` 时间戳能一一匹配，约 10 Hz。针对点云原始时间查询 `map → base_link`、`odom → base_link` 和 `odom → rslidar`，45 秒测得 449 帧成功，成功帧的采集至 TF 可查询 P95 约 148 ms。外参查询为平移 `(0.243, 0, 0.058) m`、单位旋转。
- FAST_VGICP 状态探针 12 秒内收到 120 条匹配状态，全部报告收敛。matching error 约 0.003–0.014，inlier fraction 约 0.994–0.997。同期里程计几乎静止。
- 同一 12 秒内 `/hdl_graph_slam/odom2pub` 收到 0 条，`/hdl_graph_slam/markers` 收到 0 条。`/hdl_graph_slam/read_until` 有 256 条。
- 修复图修正事件门禁后，重启 ingress 再启动 mapping，机载 ingress 收到有效图修正并持续读取 `/hdl_graph_slam/read_until`。修正事件本身年龄达到约 48 秒时，`map_correction_valid=true` 仍成立；图输入活动与点云精确时间 TF 仍新鲜。此逻辑不改写传感器时间戳，不请求最新 TF，也没有取消地图过期门禁。针对事件新鲜度改动的离线定向回归为 65 项通过。
- 修复后提交的一次约 0.5 m 影子 GOTO 被 Navigation Core 拒绝，结果为 `shared_core:start_blocked`，不是此前两次的 `localization_invalid`。该任务结束且 ledger 无活动任务。期间路径为空，候选没有非零速度，`motion_output_enabled=false`、权限为 `shadow_no_sdk`；执行桥仍为 `basic=1`、`disarmed`，实测速度为零，控制权文件为 `host`，`/airace/cmd_vel` 无发布者。
- 对随后只读捕获的 `/projected_map` 和同一 LiDAR 采集时刻的精确 `map → base_link` TF 做离线诊断，地图为 123 x 438、5 cm，起点栅格本身为自由。按当前 shared-core 常用的 0.45 m 膨胀半径，起点会因东北侧 0.395 m 处的未知格而阻塞；按 0.30 m 则不阻塞。该快照晚于失败任务，不能证明失败任务使用的是相同地图修订，故这是与失败结果相符的定位线索，尚不是失败瞬间的直接证据。没有清除未知格或降低膨胀半径。
- 读取运行进程实际使用的配置后确认，`runtime_node` 会强制启用现有 shared exploration core，配置 `nav.inflate_m=0.45`。用同一份只读快照和失败任务目标复算现有 `plan_path(..., shared_core=True)`，结果为 `shared_core:start_blocked`；0.30 m 时起点可通过，但目标变成 `shared_core:goal_blocked`。这说明不能靠降低膨胀半径来通过本次 GOTO。
- 机载压力采样时，CPU 多核使用率约 84–100%，导航 tick 计算时间 P95 约 18.7 ms，tick 间隔 P95 约 59.4 ms。完整局部规划尚未开始，不能据此证明规划负载下实时性合格。

## TF 阻断判断

机载 `hdl_graph_slam` 的 Git 工作树缺失四个被跟踪的 nodelet `.cpp` 文件，工作树状态显示为删除。当前加载库的修改时间早于该导航配置，构建对象日期为 2018 年。源码与运行二进制的对应关系尚未核实。

从 Xavier 上 HEAD 源码可见，图优化只在新关键帧或其他图约束入队时执行。静止状态下，首帧之后若未达到 `keyframe_delta_trans=1.0 m` 或 `keyframe_delta_angle=2.0 rad`，云回调会持续发布 `read_until` 并跳过关键帧入队。当前 odom 近乎不动、`read_until` 持续、图修正为零，与没有新的关键帧一致。

HEAD 将 `/hdl_graph_slam/odom2pub` 以非 latched 方式发布，并且只在优化图后发送。此次映射进程比 P6 ingress 早约 22 秒启动。因此 ingress 可能错过了启动时的首个图修正，之后机器人静止，没有新的关键帧可触发下一条修正。这是与现场时序和消息语义吻合的启动顺序缺陷。尚未通过启动前后同步抓取来确认启动瞬间是否实际发布过首条修正。机载 nodelet 源码删除和旧运行库也使运行版本行为尚未能从当前工作树完全核实。

`map2odom_publisher.py` 在尚未收到图修正时会发布单位变换。因此 TF 树中存在 `map → odom`，不能证明 SLAM 已产生图优化修正。已补充订阅图输入活动状态，以区分一次有效修正事件和之后是否仍有新点云进入图优化链路。静止期间修正事件时间戳老化不再单独使门禁失效，门禁仍要求修正最初有效、图输入持续新鲜以及每帧点云时间戳对应的精确 TF。

## GOTO 起点阻塞调查

失败任务快照位于 `shadow_trial_transport_graph.json`。稍后捕获的地图与点云时间戳精确 TF，以及按 0.45 m 半径生成的只读分析，位于 `live_map_snapshot.json` 和 `live_map_diagnosis.json`。阻塞起点的未知格中心在 base 坐标约 `(0.125, 0.375) m`，距雷达外参原点 `(0.243, 0, 0.058) m` 的平面距离约 0.393 m。运行 mapping 参数 `distance_near_thresh=0.4 m`，因此该格很可能正处于雷达距离滤波盲区，解释了为什么它持续未知并被 0.45 m 膨胀阻塞。尚未对同步原始点云逐格复核。地图诊断只用于解释起点阻塞，不改变地图数据和规划器参数。下一步应在同一失败任务的规划调用处记录地图内容哈希、规划半径、起点单元格原始值和膨胀来源，并用同步点云确认近距过滤影响；目前证据不足以清除任何占据或未知单元。

## 尚未通过的门槛

机器人反馈 `basic=1`，当前处于非运动就绪状态。安全停车和执行桥近障订阅也未验收。图修正活动保鲜门禁通过离线定向测试和机载影子观测，但导航规划仍被地图起点可通行性拒绝，尚未证明稳定输出非零安全建议。尚未进行 SDK 控制权交接、实机 S0 或任何赛段测试。机载节点保持影子运行，任务为空。没有现场安全员、急停状态与授权记录，因此不得进入自主运动。
