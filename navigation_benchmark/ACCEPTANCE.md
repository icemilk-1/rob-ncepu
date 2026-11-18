# Navigation Replay & Benchmark 验收记录

本次交付范围：离线实机数据回放、共享导航接口与 Pure Pursuit、MuJoCo 对照评测。实机部署、现场运动测试、执行器标定与深度训练属于后续工作。

## 阶段与证据

| 验收要求 | 实现与验证证据 |
|---|---|
| P0 三类真实数据 | `replay_real_data.py` 读取静止定位 JSON、地图快照与会话 JSONL；`results/real_data_replay/dataset_manifest.json` 保存哈希、时间范围、字段与关联假设 |
| 定位漂移复现 | 157 个有效样本，31.810089588 秒，x 范围 0.129835457 m；无效样本与采样间隔另行统计 |
| 起点地图诊断 | 从占据格中心重新计算最近距离 0.047368748 m；原始起点格为自由格，但原 0.30 m 膨胀配置拒绝规划 |
| 历史输入与重建边界 | 无历史目标时显式重建东向 1 m 目标；固定快照跨静止序列的假设写入报告。全部 157 次规划拒绝保留，无伪造速度 |
| 回放输出 | `commands.csv`、`summary.json`、`report.md`、数据清单；旧日志保留历史指令并列出缺口，新录制地图/目标/路径可恢复并生成建议与差值 |
| SDK/网络隔离 | `test_replay_network_isolation_and_determinism` 禁止网络构造、控制传输导入并完成两次回放；回放入口不装配 HostNode、SDK 或执行适配器 |
| P1 共享控制 | 核心位于 `lite2_sim/controllers/sensor_capture/navigation_core`；Host PointNavigator 与仿真跟踪使用同一 lookahead、tracking_command；Host 终点朝向也使用共享函数 |
| 提取兼容性 | 直行、大航向误差、近目标减速、终点对齐场景比较旧公式与共享实现；速度误差小于 1e-8，Host 状态与原因一致；36 项 Host 导航测试通过 |
| 统一接口 | 新增 NavigationDecisionObservation、NavigationControlOutput，旧点云 NavigationObservation 保持兼容；PP 与采样/PPO 适配入口提供 step(observation, path) |
| 会话录制 | 内容去重地图引用、目标/路径及版本、建议/安全输出/反馈、接收时间与已知来源、配置及源码哈希；缺失的传感器采集时间与变换保持缺失 |
| P2 完整矩阵 | `results/unified_controller_course` 9 次无故障课程；`results/unified_fault_matrix` 18 次故障课程；固定种子 42/43/45，三控制器、七段课程 |
| 覆盖核查 | `results/matrix_audit.json`：expected=27、recorded=27，missing=[]、incomplete=[]；核查原始结果存在并与账本成功标记/终止状态一致 |
| 评价指标 | 各 run 保存成功/碰撞、真值路径长度、仿真终止时间、净空、安全干预 tick、计算耗时；算法异常、超时、碰撞、起点受阻分别保留 |
| 真值隔离 | 故障修改控制输入，轨迹及碰撞由独立执行器评价；净空复算使用真值轨迹与已记录阶段高度参数，先核对逐帧时间 |
| PPO 证据 | 2997 维原编码器，模型 SHA256 `8884065f65bcf7aba2145e86af85e6113dd760622bfe3d06051b4468479eddff`；启用阶段空列表表示全阶段。原始决策日志保留动作及 guard 原因 |
| 可重复性 | 三种控制器种子 42 的完整观测重放均 passed、mismatched_frames=0、course_events_match=true；PP 三种子两批闭环速度、有效期、状态记录逐条一致，耗时排除在比较之外 |

## 最终结果

| 场景 | Pure Pursuit | 局部采样 | 已有 PPO |
|---|---|---|---|
| 无故障 | 2/3；种子 43 终点位置容差未通过 | 3/3 | 0/3；超时 |
| 邻近占据格 | 0/3；起点受阻 | 0/3；起点受阻 | 0/3；起点受阻 |
| 定位漂移 | 2/3；种子 43 碎石避障审计未通过 | 0/3；碰撞终止 | 0/3；起点受阻 |

失败是评测结果，未通过筛选、改限速或改安全配置来隐藏。成功率样本量仅每控制器每场景三次。

## 回归与复算

- Host 全量回归：689 passed；共享控制、接口边界和核心导航相关测试另有通过记录。
- MuJoCo 环境策略与净空独立测试：13 passed。净空小场景解析间距 1.6 m；时间错位或缺帧输出无效。
- 三控制器种子 42 完整重放帧数：PP 8183、局部采样 6637、PPO 2424；各 native run 的 `replay_verification.json` 保留结果。
- 修复重放时间戳：旧日志调度时钟曾覆盖 project_cloud 使用的运动时间，导致 PP 26 帧及换段事件差异。旧日志从 motion.timestamp_s 恢复原输入；新录制区分观察时间与采集调度时间。修复后 PP 零差异，未放宽比较容差。

## 数据与测量限制

旧实机会话没有同步原始雷达/深度、历史路径及完整 TF，不能声称重现其全部原始控制决策；报告逐项列出能力。静止记录的现场确认仍为 pending，漂移数值来自记录本身。

净空是采样值，不保证覆盖采样间的瞬时最小值。最终刷新可使用全部 group-3 碰撞环境与执行器包络，并保留独立碎石 XY 审计；每条记录的 clearance_scope 明确范围。安全计数为干预 tick，不能解释为独立事件次数。执行器与传感器参数仍未完成实机标定。

基线快照出现两个 controller_adapter.py 哈希，差异仅新增输入有效性检查；最早 PP 运行不调用该采样/PPO 适配层，后续采样与 PPO 使用相同版本。源码差异在报告中显式列出。

使用命令见 README.md。此前 IMPLEMENTATION_STATUS.md 为开发过程记录，本文件与最终结果账本共同作为本次交付证据。
