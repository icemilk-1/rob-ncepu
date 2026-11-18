# SCAN-Planner 接入 Lite2 的首轮审计与验收

2026-11-17

## 当前结论

SCAN-Planner 可以通过数据适配器接入 Navigation Core 的实验影子入口。当前结果支持继续开展离线研究，实机部署验收尚未通过。七个赛段的安全配置探针均未产生可执行运动轨迹，分赛段闭环通行结果仍待验证。实时三维建图、完整机身及载荷包络、支撑面与 SDK 动作能力均有待完成验证。

本轮交付包括源码审计、实际 ROS1 构建和节点运行、独立三维体积检查、受阻状态机、官方场地七类分段探针、真实 LiDAR 记录回放、Navigation Core 与 SafetyCore 影子链路。真实机器人运动验收保持待执行状态。

### 后续 P6 复测索引

本文件保留首轮结果。后续更新的权威验收与逐次数据位于 `navigation_benchmark/results/p6_scan_feasibility/`，重点查看 `ACCEPTANCE.md`、`PERFORMANCE_OPTIMIZATION.md`、`SCAN_INTERFACE_AUDIT.md` 和 `LATENCY_PROFILE.csv`。后续已将 67 帧融合从旧 Python 路径约 3.45s p95 优化至 Numba 暖态 p95 21.401ms；单个 JIT 冷启动仍约 399ms。另一次三帧真实点云规划器重放为 2 个运动 B 样条候选、1 个静止保持，和本文件中“全部静止保持”的更早独立运行不是同一次运行，二者都未接入执行器。首轮记录的 56 项测试与后续针对性 51 项测试选择不同，不能直接用数量比较覆盖范围。官方七赛段依然 0/7 候选、0/7 闭环，真实运动和机载时效均未验证。

## 版本与来源

- 上游固定提交为 `348e8a590a50a5a6bbab8d8c6dcfd171f009be26`，本地检出位于 `F:/airace/research/SCAN-Planner`，检出源码保持干净。[固定提交](https://github.com/wuyi2121/SCAN-Planner/tree/348e8a590a50a5a6bbab8d8c6dcfd171f009be26)
- 上游 README 声明测试环境为 Ubuntu 20.04 与 ROS Noetic。本地实际构建环境为 WSL Ubuntu 22.04、Debian/Ubuntu ROS1 `ros_comm 1.15.14`。ROS Noetic 官方二进制环境的构建验收仍待执行。[上游 README](https://github.com/wuyi2121/SCAN-Planner/blob/348e8a590a50a5a6bbab8d8c6dcfd171f009be26/README.md)
- 独立构建副本位于 WSL `/home/icemilk/airace_scan_runtime`。为兼容 Jammy 的 log4cxx，在副本 CMake 中使用 C++17，并加入 `-include boost/bind.hpp`。算法源码保持上游版本。构建脚本为 `navigation_benchmark/scan_build_ros1.sh`，构建日志副本随结果保存。
- 官方物理源为 `resources/training-package-v8/robotics-bench-go2-competition-training-resources/scene/mujoco/competition-course.mjb`。本轮复用现有导入器生成的 Lite2 场景，包含 772 个官方静态几何体。
- MJB 基础底板 `base_ground_flat_independent_12x10` 中心为 `(6,5,-0.08)` 米，半尺寸为 `(6,5,0.08)` 米。赛区采用 `x∈[0,12]、y∈[0,10]`。既有 `official_course.json` 的 `field_size_m=[26,22]` 是现有栅格范围配置，新增验收文件单独记录实际赛区边界。

## 接口差异与接入选择

| 项目 | 现有系统 | SCAN-Planner | 本轮接入方式与限制 |
| --- | --- | --- | --- |
| 定位与建图 | ROS1、FAST_VGICP、hdl_graph_slam | 消费 `nav_msgs/Odometry`，规划器自身维护局部三维滑动地图 | 沿用已有定位来源，提供统一帧的机身位姿与传感器位姿 |
| LiDAR | `/rslidar_points`，已有 `base_link→rslidar` TF | `/grid_map/cloud` 为 `PointCloud2`，传感器位姿为 Odometry | 外部完成有时间戳的坐标变换，使用 `cloud_is_world=true`、`need_extrinsic=false` |
| D435i | 现有深度链路与安全门禁 | `sensor_type=depth` 是可选输入模式 | 保留原有深度链路。上游当前选择 LiDAR 或深度，其配置接口没有同时融合两者的开关 |
| 全局路径 | A* 生成二维米制路径 | `fsm/navi_mode=3` 接收 `/initial_path` 的 `nav_msgs/Path` | `reference_path_xyz` 约定输入 z 为支撑面高程，上游 `pathCallback` 再加 `body_height` |
| 其他导航模式 | 点目标、探索 | 模式 1 为 RViz 目标，模式 2 为预置路点 | 本轮选模式 3，保留现有全局路径算法 |
| 局部规划输出 | `VelocityCommand(vx,wz,created,expiry)` | `/planning/bspline` 自定义 `scan_planner/Bspline` | 使用公布的阶次、控制点和结点向量求值，转换为带版本、帧、时钟与会话身份的三维候选路径 |
| 跟踪 | 已有 Pure Pursuit、局部采样 | 开环发布合成 Odometry，闭环发布 `Twist(vx,vy,wz)` | 影子适配复用现有 Pure Pursuit 的 vx/wz 契约，独立校验其预测运动体积 |
| 执行安全 | SafetyCore、SDK、机载门禁 | 上游控制器没有本项目的 SDK 权限状态和门禁接口 | 影子结果经过私有 SafetyCore 实例。现有执行入口继续拥有指令裁决权 |
| 路径受阻 | 现有恢复逻辑 | FSM 重规划、紧急停止，默认失败计数上限 1000 | 新增有界重规划状态机，探针将上游上限设为 3，恢复依赖新路径版本 |
| 机身 | 现有仿真导航盒半尺寸 `.30,.22,.23` 米 | 双圆柱，默认半径 `.25`、偏移 `.18`，垂直膨胀上下各 `.1` 米 | 本轮维持既有盒尺寸并加 `.08` 米裕量，独立检查其完整三维体积 |

接口来源为上游 `plan_manage/launch/run.launch`、`advanced_param.xml`、`scan_replan_fsm.cpp`、`closed_loop_controller.cpp`、`open_loop_controller.cpp`、`plan_env/src/grid_map.cpp` 与 `plan_env/include/plan_env/grid_map.h`。

### 必须处理的源码语义

1. `grid_map.cpp` 中 LiDAR 和深度外参写在 C++ 中。LiDAR 默认平移为 `(-.011,-.02329,.04412)` 米，与当前 Lite2 静态 TF `(.243,0,.058)` 米有差异。新增影子入口使用已转换的点云与传感器位姿，禁用上游固定外参。
2. LiDAR 回调使用最近一次传感器位姿，没有对每帧点云执行严格时间同步。实机入口需要时间对齐和帧龄检查。
3. 双圆柱的朝向来自 yaw，几何查询无法直接覆盖完整 roll/pitch 姿态和载荷外形。独立检查使用 xyz、roll、pitch、yaw，并检查路径点之间的扫掠体积。
4. `getInflateOccupancyFromBuffer` 返回膨胀缓存值，未知体素初值与空闲碰撞缓存没有形成统一的拒绝语义。独立三维检查始终拒绝未知体积。
5. `Bspline.msg` 没有标准 Header。单独收到 B 样条消息无法确认帧、上游会话或原始路径版本。实验适配器要求调用者提供这些身份信息。
6. 上游紧急停止会发布控制点重合的静止 B 样条。本轮实际运行已观察到该行为。适配器将其识别为 `scan_stationary_hold` 并返回零速度，新增了专项回归测试。
7. 上游闭环控制器缓存 `have_odom/receive_traj`，缺少本项目要求的持续帧龄门禁。本轮仅运行上游规划节点，跟踪由数据适配器复用现有实现。
8. 三维路径的 z 变化尚缺乏 Lite2 SDK 对应的可验证支撑与姿态执行合同。适配器拒绝超出实验限制的垂直变化与倾斜姿态，要求显式支撑面有效证据。

## 已实现的代码

- `navigation_core/spatial_guard.py` 提供有来源的固定机身包络、占据/空闲/未知三态地图，以及带 roll/pitch/yaw 的扫掠体积检查。通过位移与旋转表面位移上界扩张采样体积，覆盖采样间隙。触碰、未知、过期、未来时间戳、帧不一致和计算预算超限均拒绝。
- `navigation_core/scan_adapter.py` 提供 SCAN B 样条求值、参考路径高程转换与 `step(observation,path)`。复用现有 Pure Pursuit，并额外检查跟踪指令预测体积。跨会话、地图版本、路径版本、时钟、帧和静止保持消息均有拒绝分支。
- `navigation_core/race_stages.py` 提供分段顺序管理、超时、取消、观测失效、有界重规划和操作员介入状态。受阻后同一旧路径版本无法重新获得跟踪状态。赛段推进要求当前段的独立完成证据。
- `hardware/scan_planner_shadow.launch` 提供隔离输入和输出话题的规划入口。已执行 `roslaunch --dump-params` 解析检查，输出保存为 `launch_parameters.yaml`。
- `navigation_benchmark/scan_ros_probe.py` 在独立 loopback ROS master 中运行实际上游规划节点。`scan_race_benchmark.py` 负责官方场地探针、现有 A* 对照、三维审计与真实记录影子检查。

当前机身配置来源为既有仿真导航盒，物理测量状态为 false。其 `.60×.44×.46` 米尺寸和 `.08` 米裕量在各赛段一致。整机、腿部运动包络、线缆、LiDAR 和 D435i 载荷外形还需要现场测量与接触语义验证。

## 官方场地结果

### 原有导航短距离复测

实际入口为 `lite2_sim/.venv-mujoco/Scripts/python.exe lite2_sim/run_mujoco.py --scene official_course --navigate --headless --goal-x 1.5 --goal-y 1 --controller local_sampling`。

输出位于 `lite2_sim/runs/mujoco_20261117_101624_ed25ef`。从 `(1,1)` 米到 `(1.5,1)` 米的目标到达检查通过，目标误差为 `0.0957406` 米，执行器碰撞计数为 0，关节与传感器检查通过。执行模型为已有 mocap 速度响应模型，物理步态与真实越障能力仍待验证。

### 七类赛段探针

分段输入位于 `config/scan_race.json`。坐标由工程测试选择，路线有效性尚待进一步审核。初始观测为官方场地中的理想 32 层、垂直视场 120° LiDAR。参考路径支撑高程使用明确标注的仿真真值探针，来源记录在 `inputs.json`。

| 赛段 | SCAN 实际节点输出 | 现有 A* 单帧对照 | 参考探针碰撞样本/总样本 | 闭环赛段通过 |
| --- | --- | --- | --- | --- |
| 坡道 | 静止保持 B 样条 | start_blocked | 0/58 | 待验证 |
| S 弯 | 静止保持 B 样条 | start_blocked | 27/97 | 待验证 |
| 死胡同 | 15 秒内无 B 样条输出 | start_blocked | 18/86 | 待验证 |
| 乱石 | 15 秒内无 B 样条输出 | start_blocked | 31/41 | 待验证 |
| 隧道 1 | 15 秒内无 B 样条输出 | start_blocked | 27/31 | 待验证 |
| 隧道 2 | 静止保持 B 样条 | start_blocked | 6/58 | 待验证 |
| 隧道 3 | 15 秒内无 B 样条输出 | start_blocked | 25/38 | 待验证 |

现有 A* 对照调用原有 `plan_grid`，使用官方默认 `.34+.26=.60` 米总规划半径。表中 start_blocked 反映冻结单帧输入下的起点合法性，原有导航会话的连续建图和恢复效果需要单独测试。

参考探针用于暴露路线和几何问题。死胡同探针起点已有几何碰撞，S 弯和隧道 3 起点也达不到 `.08` 米净空裕量。这些夹具需要重新选择有效起点和检查点后开展闭环验收。参考路径碰撞计数用于几何审计，规划器最终路径的计数另存于 `segment_results.json`。

上游当前没有给出可执行运动候选，因此闭环追踪测试停留在进入条件失败阶段。隧道 1 在官方资源包中明确为不可通行，本轮保持停车，但仍需增加能明确识别通道尺寸不足的语义验收。

坡道参考探针的最小盒体净空约 `.035` 米，低于固定 `.08` 米裕量。对于 `.05` 米体素，部分近地面占据体素会与膨胀后机身体积相交，需要更精确的局部几何表达和支撑面处理。

## 三维碰撞漏检与净空

使用 MuJoCo `mj_geomDistance` 对既有机身盒和官方原始碰撞几何独立求解。

- 七条参考探针共 409 个姿态样本，其中 134 个发生机身盒几何碰撞。
- 三维门禁在这些碰撞阳性样本中放行 0 个，测得危险放行漏检为 `0/134`。
- 在全部 409 个样本中，361 个以占据体积相交拒绝，48 个以未知体积拒绝，安全放行数为 0。
- 该结果同时说明当前门禁缺乏可通行样本上的有效放行能力。漏检数字仅适用于这些探针、既有盒体与理想 LiDAR 观测。
- 整机与腿部、传感器盲区、真实薄杆和悬垂物、动态障碍、定位与外参误差、运动时延及真实碰撞真值仍待验证。真实 LiDAR 回放的碰撞漏检率为空值。

## 真实 LiDAR 影子运行（初始提取版，已由 P6 raw-bag 复核修正）

使用既有静止记录 `navigation_benchmark/results/p5_real_calibration/recordings/20261116_204729`，其中 manifest 记录 `operator_stationary_confirmed=true` 与 `motion_authorized=false`。

1. 初次回放从 67 个原始 `/rslidar_points` 抽样帧构建逐帧 `base_link` 局部图，使用静态雷达到机身安装变换；未把机身 Odometry/TF 纳入该门禁。39 帧以占据体积拒绝，28 帧以未知体积拒绝。全部诊断发送量为零。此数字只描述初始局部帧检查，不能用作带同步姿态的最终统计。
2. 初次准备通过旁路 `samples.jsonl` 得到 58 帧可在 100ms 内找到 Odometry、9 帧未匹配，并从中选三帧。后来发现该旁路含原始 bag 末尾之后的位姿，故“三帧均有 bag 内同时间戳 Odometry”的判断已撤回；校正结果见本文末尾的 P6 raw-bag 复核。
3. 早期三帧输入以 `odom` 数值临时标为 `map`。此步骤只验证点云可触发上游节点，不验证 `map↔odom` 运行时变换或精确同步，且不应把当时的输出状态替代为 P6 的 raw-bag 重放结果。
4. 当次影子链的 SDK 状态 Host 单调时钟与 ROS 记录时间没有可验证转换，因此 SafetyCore 对缺少有效状态帧的输入给出 `zero_reason=state_timeout`；这一安全拒绝仍成立。
5. 影子高程参考使用显式记录的诊断假设，支撑有效状态为 false。该部分为历史静止记录回放，连续实时影子运行仍待验证。

## 性能开销

各次运行均为桌面本地测量。CPU、ROS 进程、Python 地图处理和文件通信的计时范围分别保存在结果中。

| 测量项 | 结果 | 范围 |
| --- | --- | --- |
| 现有 A* 单次规划 | 约 1.67–2.09 ms | 七个单帧起点拒绝分支 |
| 上游规划进程 RSS | 约 202–220 MiB | 官方七探针，100 ms 周期采样峰值 |
| 上游到静止保持消息 | 约 51–60 ms | 三个收到保持消息的官方探针，从发参考路径计时 |
| 其余上游探针 | 15 s 超时 | 包含观测重复发布和启动等待 |
| Python 三维地图构造 p50 / p95 | 3240 / 3446 ms | 67 帧真实 LiDAR |
| Python 体积门禁 p50 / p95 | 3.66 / 5.29 ms | 同批真实帧，发生首次拒绝即返回 |
| 真实记录上游保持响应 | 约 53–58 ms | 三组静态点云 |

保持消息的响应时间无法代表成功局部规划时延，首次拒绝的门禁时间也无法代表长路径全部检查开销。Python 光线融合实现超出 10 Hz 输入的 100 ms 帧预算，实时部署需要更高效的局部三维表示及独立实时性复验。

## 安全与部署结论

本轮硬件依赖保持原有 ROS1、FAST_VGICP、hdl_graph_slam、LiDAR、D435i、Lite2 SDK、SafetyCore 与机载门禁。新增代码通过显式实验入口调用。现场操作员批准与相关安全验证仍是低速分赛段实机测试的进入条件。

当前适用范围为离线算法比较、接口联调和停车语义验证。实机部署的进入条件尚未满足，原因包括有效运动候选缺失、赛段夹具与路线尚待审核、三维融合实时性不足、支撑面合同与完整机身包络尚未验证。

后续验证顺序保持为有效赛段夹具与几何合同、官方场地闭环比较、同步真实数据连续影子验证、安全验证和现场操作员批准、低速分段实机验收。

## 验证记录与复现

新增专项和现有 Navigation Core、控制适配器、Pure Pursuit、SafetyCore、影子回放相关测试共 56 项通过。更广的 MuJoCo 会话测试在系统 Python 与仿真虚拟环境的依赖混用中遇到 SciPy/NumPy ABI 与 DLL 加载问题，该扩展测试组保持未验证。官方场地复测使用原有仿真虚拟环境独立运行成功。

Windows 数据准备与分析入口如下。

```powershell
& ./lite2_sim/.venv-mujoco/Scripts/python.exe navigation_benchmark/scan_race_benchmark.py prepare --output navigation_benchmark/results/scan_race_20261117 --scene lite2_sim/runs/mujoco_20261117_101624_ed25ef/scene.xml
wsl -d Ubuntu-22.04 -- bash /mnt/f/airace/navigation_benchmark/scan_build_ros1.sh
wsl -d Ubuntu-22.04 -- bash /mnt/f/airace/navigation_benchmark/scan_run_probe.sh
& ./lite2_sim/.venv-mujoco/Scripts/python.exe navigation_benchmark/scan_race_benchmark.py analyze --output navigation_benchmark/results/scan_race_20261117
& ./lite2_sim/.venv-mujoco/Scripts/python.exe navigation_benchmark/scan_race_benchmark.py real-shadow --output navigation_benchmark/results/scan_race_20261117
& ./lite2_sim/.venv-mujoco/Scripts/python.exe navigation_benchmark/scan_race_benchmark.py real-prepare --output navigation_benchmark/results/scan_race_20261117/real_upstream
wsl -d Ubuntu-22.04 -- bash /mnt/f/airace/navigation_benchmark/scan_run_probe.sh /mnt/f/airace/navigation_benchmark/results/scan_race_20261117/real_upstream
& ./lite2_sim/.venv-mujoco/Scripts/python.exe navigation_benchmark/scan_race_benchmark.py real-analyze --output navigation_benchmark/results/scan_race_20261117/real_upstream
```

结果主目录为 `F:/airace/navigation_benchmark/results/scan_race_20261117`。包含 `inputs.json`、`segment_results.json`、`real_lidar_shadow.json`、`ros/upstream_results.json`、`real_upstream/pipeline_shadow.json`、上游日志、输入点云与来源哈希。最初保留 1000 次重规划的结果存于 `initial_retry1000`，最终探针使用 3 次失败上限。

## P6 原始 LiDAR bag 同步复核更正

2026-11-17 后续复核发现，最初提取索引未导出 `/odom` 与 TF 消息；三帧重放准备还使用了旁路 `samples.jsonl`，其中含有原始 bag 末尾之后的 odom。因此本文件“没有全帧同步 TF”的概括与“三个所选姿态均在原始记录时间范围内”的暗示均不再作为当前判断。两份原始 bag 实际包含 `/rslidar_points`、`/odom`、`/tf`、`/tf_static`；原始 bag 1Hz 样本复核为 57/67 帧 odom 差值 ≤50ms、1 帧滞后约 299.826ms、9 帧滞后超过 360ms。50ms 仅作诊断分桶，不是部署门限。较旧的 67 帧统计仍可用于其本地帧融合计时，但没有消费同步 TF；当前姿态有效子集的重配对逐帧数据见 `navigation_benchmark/results/p6_scan_feasibility/real_lidar_tf_revalidated_shadow.json`。

按 raw bag 重新裁定三帧 SCAN 输出：`real_00` 是静止 hold；`real_01` 是一条与 raw odom 同时间戳的运动 B-spline 候选，但 Navigation Core 因支撑面未验证拒绝，观察地图体积门禁首先遇到 1,825 个未知格；`real_02` 虽在旧旁路重放中生成候选，原始 bag 的机身 odom 比云帧早 299.826ms，故该候选不计作同步有效候选。两条有效帧最终均由 SafetyCore 因没有可映射到其单调时钟的状态帧而保持零输出。逐帧结果见 `navigation_benchmark/results/p6_scan_feasibility/real_upstream_probe/pipeline_shadow.json`。在线 TF、移动多帧图、碰撞真值和真机执行仍未验证。
