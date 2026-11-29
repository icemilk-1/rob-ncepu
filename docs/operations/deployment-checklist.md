# 部署与现场清单（2026-11-21）

本清单是现场部署的唯一入口。它记录权威文件位置、证据等级、只读前置检查和执行顺序，
并说明 2026-11-20 整理时移走/修正的内容。

## 1. 权威文件位置

| 用途 | 权威路径 | 说明 |
| --- | --- | --- |
| 厂商桥接、执行门禁、ROS 节点、启动脚本 | `lite2_sim/hardware/` | 由现行安装器和 ROS 启动脚本引用 |
| systemd 安装入口 | `deploy/lite2_autostart/install.sh` | 安装 vendor bridge、nav-stack 和 web-console，清理重复的 ingress/navigation 单元 |
| 上位机 | `host_ui/` | 启动必须显式 `--config host_ui/config.json` |
| 首次低速运动候选包 | `dist/lite2-day-candidate-20261120/` | 冻结包，含现场操作单与记录模板 |
| 机载影子候选包 | `dist/onboard-shadow-m25-20261119/` | 冻结包，仅 Shadow |
| 旧的根目录副本 | `F:\airace_archive\20261121\legacy\root_duplicates_20261120\` | **不要使用**；已移出工作区归档并从 git 移除；其中 `lite2_live.py`、`bridge_runtime.py`、`airace-vendor-bridge.service` 是过期版本 |
| `tmp/ssh_push.py`、`tmp/real_control_verify.py` 等 | 不存在于本工作区 | 旧工作区脚本，未随迁；替代工具见 §5 |

> 仓库根原先的 `MANIFEST.sha256` 是 2026-11-20 10:46 的全仓库哈希快照，在当天后续改动后已过期，
> 会让 `scripts/lite2_day_candidate_acceptance.py` 的清单校验失败；整理时已随旧副本移入
> `F:\airace_archive\20261121\legacy\root_duplicates_20261120\`。需要完整性清单时重新生成。候选包内的
> `MANIFEST.sha256` / `SHA256SUMS` / `MANIFEST.json` 未改动，仍然有效。

## 2. 三条部署轨道与证据等级

分级口径：VERIFIED（代码 + 可复现运行证据）／OFFLINE-ONLY（仅 Windows、WSL 或仿真）／
UNVERIFIED（有代码无运行证据）／NEEDS-HW（只能上真机判定）／BLOCKED（有证据表明当前不可行）。

| 轨道 | 内容 | 当前等级 | 依据 |
| --- | --- | --- | --- |
| A. 上位机低速控制 | Windows `ssh_ros` → 机载桥接 → 厂商 UDP | 回归 OFFLINE-ONLY；本工作区版本 **UNVERIFIED on hardware**；行走/停车/急停 **NEEDS-HW** | `docs/acceptance/lite2_day_candidate_20261120.md`；真机历史证据来自旧工作区 2026-11-14 |
| B. 机载影子导航 M2.5 | `python -m lite2_sim.onboard`，无 SDK 输出 | WSL/Windows 联测 **VERIFIED**；Xavier/aarch64 **NEEDS-HW**；运动输出 **BLOCKED（按设计未实现）** | `docs/subsystems/onboard/reports/M25_ONBOARD_INTEGRATION_REPORT.md` |
| C. ROS 建图/定位栈 | `navigation_mapping.launch` + hdl_graph_slam + ingress | **NEEDS-HW**；定位有效需收到新的原始图优化事件 | `lite2_sim/ONBOARD_ROS1.md` |

三条轨道互不替代：B 通过不等于 A 通过，A 的点动通过也不等于 S0 运动验收。

### 2026-11-28 窄通道与到点验收口径

对应 TEB 第四批（[TEB_MIGRATION_20261125.md](../subsystems/onboard/TEB_MIGRATION_20261125.md) §2.5）；
证据分级仍为 OFFLINE-ONLY → NEEDS-HW，S0 仍未收口。

- **场地 `nav.inflate_m`**：仓库默认档 **`0.45`**（`config.json` 与 `config.example.json` 一致），
  覆盖机身 0.60×0.44 m 的外接半径 sqrt(0.30²+0.22²)=0.372 m，即整车（含车角）都在膨胀保护区内。
  11-25 定的"现场先试 `0.40`、仍卡再降 `0.38`（最小安全档）、`0.35` 不写入常规配置、`0.30` 不采用"
  **继续有效**。今天（11-29）的往返记录：`2745bd2` 误把 `config.json` 提交成 `0.20`（低于外接半径，
  守卫测试当场红）；短暂试过 `0.30` 的窄通道档；操作员最终决定**全部回到 0.45**。任何低于 `0.372`
  的配置都会让 `normalize()` 每次启动发"不得视为碰撞保护已覆盖"告警，那是设计如此，不是配置错误。
- **`nav.inflate_m` 的作用域（容易踩）**：它只喂给**上位机侧**——`host_ui/app/nav.py` 的可达性/失败诊断
  与探索重规划（`exploration_control.py`）。机载 move_base 的膨胀写死在
  `lite2_sim/hardware/teb/common_costmap_params.yaml` 的 `inflation_radius: 0.45`（局部）与
  `global_costmap_params.yaml` 的 `0.80`（全局），**改 config.json 不会改机上 costmap**。两侧现在
  同为 0.45，属一致状态；若将来只下调其中一侧，上位机就会提出机载 `goal_blocked` 拒绝的目标，
  排查时比对 `shared_frontier_goal_failed` 事件 detail 的 `inflate_m` 与
  `goal_diagnosis.inflation_radius_m` 即可分辨。
- **机载窄通道真正的旋钮**：不在 inflate，而在 `teb_local_planner_params.yaml` 的
  `min_obstacle_dist`（11-29 14:18 起 `0.30 → 0.20`、`weight_inflation 0.1 → 0.8`）。该文件同时删掉了
  原来"footprint 0.60×0.40 与 `min_obstacle_dist`/`inflation_dist` **尚未按真实机身包络标定**"的注释，
  所以这组值目前**未标定**，属 NEEDS-HW，不得当成已验证的安全余量。已作为待闭环条目写进
  [S0 实机运动门禁](../subsystems/onboard/S0_REAL_ACCEPTANCE.md)（含 footprint `±0.30×±0.15`
  与文档机身 0.60×0.44、被删注释 0.60×0.40 三个尺寸互相矛盾的对账要求，以及必须现场
  `rosparam get` 实际加载值而不是引用仓库文件）。
- **顺序**：先开启障碍门禁并完成机身包络标定，再调 `inflate`；`inflate_m < 0.372` 时不得把 costmap
  当成碰撞保护来汇报，只能依赖 TEB footprint + 障碍门禁 + 低速实机验收。
- **新键就地补、不整文件覆盖**：`teb_motion.result_grace_s=1.0`、
  `explore.finish_region_min_goals=1`、`onboard.finish_marker` 五键
  （`min_goals`/`min_distance_m`/`finish_region_margin_m`/`require_image_valid`/
  `require_localization`）。
- **部署/回滚**：先备份现场 `host_ui/config.json` 与 `source/`；逐文件 sha256；
  runtime 与适配器配套部署；桥不重启。回滚到部署前 tag 并恢复配置。
- **现场验收 6 项**：配置静态回读、≤1 m GOTO、连续 10 个 frontier、不同 H 起点不误判、
  窄通道通过、现场证据归档；证据分级 OFFLINE-ONLY → NEEDS-HW，S0 仍未收口。

### 2026-11-28 建图地面带部署与重建前置

对应 [地面相对占据部署记录](../acceptance/ground_band_deploy_20261128.md)。

- **重建前置（必读）**：重建 `releases/corridor-algorithms-20261121/octomap_ws` 前必须先
  `source /home/ysc/jueying_mapping_localization_ws/devel/setup.bash`。否则 catkin 重新生成的
  `devel/setup.*` 会把 `ROS_PACKAGE_PATH` 重置为只剩 corridor，`rslidar_pointcloud` 解析失败、
  建图 `roslaunch` 启动即退。重配后回读 `ROS_PACKAGE_PATH` 应为 corridor + jueying + `/opt/ros` 三段。
- 部署使用 Release 构建。资源受限时可以单独指定 `octomap_server_node` 目标。
- 旧部署的回滚备份为 `/home/ysc/airace_p6_onboard/backup_octomap_ground_band_pre_20261128.tar.gz`。

### 2026-11-28 导航修复批次

- 新工作区在 Xavier 的 `/home/ysc/airace-nav-fix-3ms7h1tc/ws`。导航脚本在定位工作区之上加载 OctoMap overlay。核对运行进程的可执行文件路径和 `/octomap_server/correction_frame`。
- 小簇过滤默认值为 0。细柱和椅腿使用现场目标验证。主图收到超出 0.50 m 或约 10° 的地图校正后清除旧占据，后续扫描逐步恢复覆盖。
- 现场反馈外廓为 60 × 30 cm。机体坐标原点到各边的距离、制动数据和障碍观测标定仍待实测。厂商桥与控制台均要求障碍门禁，缺少标定时运动保持锁定。
- 本批机载源码备份位于 `/home/ysc/airace-nav-fix-3ms7h1tc/before.tgz`，同目录另存前沿重试和障碍观测节点旧版。systemd 配置及原 nav.env 备份位于 `/var/backups/airace-nav-fix-3ms7h1tc/`。历史配置中含禁用门禁的设置，回退导航时保留当前运动锁。

## 3. 只读前置（任何启动之前）

Windows：

```powershell
cd F:\airace_clean
python scripts/check_environment.py
ping 192.168.1.103
```

Xavier（`ssh ysc@192.168.1.103`，只读）：

```bash
/usr/bin/python3 -V
/usr/bin/python -V
bash <部署根>/scripts/check_xavier_time.sh
systemctl show airace-vendor-bridge.service airace-nav-stack.service airace-web-console.service \
  airace-onboard-navigation.service airace-onboard-ingress.service \
  -p LoadState -p ActiveState -p MainPID -p FragmentPath --no-pager
ss -lntp 'sport = :8720'
ps -eo pid,ppid,cgroup,args | grep -E '[l]ite2_sim.onboard|[o]nboard_ros_ingress|[l]ite2_live'
```

要确认的事实：

- 三套解释器互不混用：桥接 Python 3.6、机载 runtime Python 3.10+、ROS ingress `/usr/bin/python`（Melodic Py2）。
- 时钟已同步（机器人历史上是 2018 年）；未同步时录制时间轴不可用。
- 同一 ledger 只有一个 owner；8720 监听 PID 的 cgroup 与预期启动方式一致。
- 桥接和机载导航不要同时用 systemd 与 roslaunch 两种方式启动。

## 4. 安装 systemd 单元

在现场确认可切换控制权和重启服务后，在 Xavier 的源码根目录执行：

```bash
sudo bash deploy/lite2_autostart/install.sh --deploy-root "$PWD" --user ysc
```

安装器会启用并重启 nav-stack 和 web-console。它会启动新装的 vendor bridge，并在桥接
drop-in 有变化时重启正在运行的桥接。控制权文件缺失或处于 `host` 模式时，安装器会将其写为
`release`。安装器也会停用并移除旧的独立 ingress/navigation 单元。

安装后检查服务、端口和 ROS 话题：

```bash
systemctl status airace-vendor-bridge.service airace-nav-stack.service airace-web-console.service --no-pager
ss -lntp 'sport = :8720'
rostopic echo -n 1 /airace/execution
rostopic echo -n 1 /airace/onboard/ingress_status
```

从 Windows 同步并安装时可运行 `deploy/lite2_autostart/deploy_xavier.ps1`，该脚本调用同一个安装器。
按 `lite2_sim/ONBOARD_ROS1.md` 手动排障前，先停止对应的 systemd 服务以避免重复启动。

### 部署前预览与观测

在 Xavier 的机载 Python 3.10 虚拟环境内安装已锁定的依赖：

```bash
python -m pip install --require-hashes -r lite2_sim/requirements-onboard-lock.txt
python -m pip check
python -m lite2_sim.onboard --help
bash deploy/lite2_autostart/install.sh --deploy-root "$PWD" --user ysc --render-dir /tmp/airace-unit-preview
```

安装器关闭桥接和机载执行的障碍门禁，障碍数据保留用于诊断。按 §5 现场执行顺序完成低速点动与停车验证。

`/api/metrics` 复用 HTTP API 的认证，提供进程运行时间、链路状态、急停状态和最新状态帧时龄。
服务标准输出由 journald 管理。`deploy/lite2_autostart/airace-bridge.logrotate` 模板已于 2026-11-29 删除（当前 `airace-vendor-bridge.service` 不再写该路径，仓库内也无其他引用）；若现场旧桥接仍写入 `/tmp/airace_bridge.log`，
可在现场自行写一条 `/etc/logrotate.d/airace-bridge` 规则（`daily`、`maxsize 10M`、`rotate 5`、`copytruncate`），
并用 `logrotate -d /etc/logrotate.d/airace-bridge` 验证规则。

## 5. 现场执行顺序（A 轨道优先）

前提：与机器人同网段、急停在手、场地清空、App/遥控器不占控制终端。

1. 启动上位机（显式配置，关闭录制）：

```powershell
$env:HOST_UI_SSH_PASSWORD = "<机载 ysc 密码>"
cd F:\airace_clean
python host_ui/run.py --link ssh_ros --config host_ui/config.json --no-open
```

2. 只读体检（不发运动指令）：

```powershell
python host_ui/tools/real_robot_acceptance.py --out docs/acceptance/host_ui_real_readonly_20261120.json
```

3. 姿态专项（站立/趴下，不行走、不使能）：

```powershell
python host_ui/tools/verify_posture_cycle.py --out docs/acceptance/posture_cycle_20261120.json
```

4. 有人监护的低速点动，按 `dist/lite2-day-candidate-20261120/现场操作单.md` 逐项记录：

```powershell
python host_ui/tools/real_robot_acceptance.py --allow-motion --confirm "现场有人监护" --speed 0.05
```

点动必须记录：控制器收到的目标速度、桥端实际 UDP 包、机器人是否平移、零速后残余位移，
以及 `stop_feedback.status`（`zero_sent` / `vendor_zero_confirmed` / `feedback_insufficient`）。

5. 只有点动通过后才做断开/取消测试，再谈 Xavier 规划 GOTO。

## 6. 回滚

- 先用现场负责人确认的方式停止服务，保留日志、ledger 快照和 `/tmp/airace_bridge.log`。
- 恢复上一版 unit / 配置 / `lite2_sim/hardware/` 文件；核对文件哈希与端口占用。
- 状态不清楚时保持停机，不靠猜测重启。

## 7. 本轮整理做了什么

- 根目录 29 个与 `lite2_sim/hardware/` 重复的文件曾移入 `legacy/root_duplicates_20261120/`；2026-11-21 结构整理时已归档到 `F:\airace_archive\20261121\legacy\root_duplicates_20261120\` 并从 git 移除。
- `host_ui/README.md` 与 `docs/subsystems/host_ui/REAL_ROBOT_CHECKLIST.md` 中 `cd F:\airace` 改为 `F:\airace_clean`；
  删除对不存在脚本的调用，替换为工作区现有工具。
- systemd 安装统一由 `deploy/lite2_autostart/install.sh` 执行。
- `run_bridge_service.sh` 改为在脚本自身目录启动，不再依赖旧的部署根路径；
  `run_onboard_ros_ingress.sh` 支持 `AIRACE_EVIDENCE_ROOT`，证据默认写回部署根 `evidence/`。

本轮整理**不改变任何验收状态**：S0 实机运动、停车距离、进程兜底、定位时效、独立三维障碍门禁、
SDK 控制权切换、P6-VISION 第 9 阶段仍为未通过或待现场。