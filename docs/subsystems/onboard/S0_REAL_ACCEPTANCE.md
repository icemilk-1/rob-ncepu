# S0 real acceptance

当前未通过S0实机运动验收。

机载服务独立启动、本地ROS输入接收已有运行证据。定位原始地图校正、机载独立障碍门禁、SDK控制权切换、机身包络与安全非零候选仍待验证。

最近读取电量17%，解除使能。下一次现场运动前需要重新确认电量、现场授权、空旷平地及现有急停可用性。后续按用户要求完成短程运动，再做实际网络失联停车。S弯、分岔、坡道、乱石、隧道与YOLO联合搜救均待验证。

## 机身包络与 TEB 安全距离（2026-11-29 新增待闭环项，当前 UNVERIFIED）

上表里的"机身包络"到今天为止仍没有可复现的落盘取证，而且**三个来源的机身宽度互相不一致**，
这直接影响 TEB 会不会蹭到东西，必须先收口再谈自主探索：

| 来源 | 机身横向尺寸 | 由此得到的单侧余量 |
| --- | --- | --- |
| `teb_local_planner_params.yaml` 实际配置 | footprint `±0.30 × ±0.15`（0.60 × **0.30**） | TEB 只按 0.15 m 半宽算障碍距离 |
| `TEB_MIGRATION_20261125.md` P1-a 的膨胀判据 | 0.60 × **0.44**，外接半径 sqrt(0.30²+0.22²)=0.372 | `nav.inflate_m=0.45` 覆盖整车 |
| 11-29 14:18 改动删掉的那行注释 | 写作厂商多边形 0.60 × **0.40** | 已无正文可依 |

若真实半宽是 0.22 m 而 footprint 只有 0.15 m，则 `min_obstacle_dist: 0.20` 换算到**实际车体**
只剩约 **0.13 m** 的横向余量；`inflation_dist: 0.45` + `weight_inflation: 0.8`（同批从 0.1 提到 0.8）
只是软惩罚，不是硬约束，权重提高后贴近障碍的路径反而可能因代价权衡而被选中。
**不得**把"yaml 里有 min_obstacle_dist/inflation_dist"当作碰撞保护已标定。

### 现场需要产出什么

1. **实测包络**（卷尺，含腿最大外展、LiDAR/线缆外凸、站立与最低允许姿态各一次）：
   长、宽、对角外接半径，记录测量点与姿态 `basic` 值；与上表三个数字逐一对账。
2. **`rosparam get` 实际加载值**（不是仓库文件值）：`/move_base/TebLocalPlannerROS/min_obstacle_dist`、
   `inflation_dist`、`weight_inflation`、`footprint_model/vertices`，以及
   `/move_base/local_costmap/inflation_layer/inflation_radius`。部署目录常与仓库不同步，
   11-29 那次改动是否真的上了机，只能这样判定。
3. **窄缝通过取证**（低速档、监护人 + 物理急停、单次授权、短行程）：两侧障碍间距取
   `实测宽 + 2×min_obstacle_dist` 上/下各一档，记录是否触发 `goal_blocked`、
   TEB 是否输出贴墙轨迹、以及 `trajectory_pub` 的最小障碍距离实测值。
4. **冲突项判定**：若实测宽度 > 0.30 m，则 footprint 必须改成实测值并重跑 3；在改完之前，
   窄通道相关的 GOTO/探索目标一律按 **BLOCKED** 处理，不得用 `inflate_m` 调小来"绕过去"
   （`nav.inflate_m` 只影响上位机侧判定，改它不会让机载更安全）。

### 停止条件

出现任一情况立即急停并记为失败：蹭/碰任何障碍；`min_obstacle_dist` 实测低于上表算出的余量；
现场 `rosparam` 与仓库值不一致；监护人判定轨迹贴墙。全部产出物按现有口径写入
`docs/acceptance/`（附 `rosparam` 与卷尺记录），路径不得改名。

等级：**UNVERIFIED**（有配置，无运行证据）。
