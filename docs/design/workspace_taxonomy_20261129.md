# 工作区目录归类（2026-11-29）

本文件只做**逻辑归类**：给出现有顶层目录一份统一的分类表，方便"这个东西该放哪 / 该去哪找"。
**不改动任何物理路径**——`lite2_sim/`、`host_ui/` 等目录名、层级、`parents[1]`/`parents[2]` 锚点全部保持不变，
理由见 [../CLAUDE.md 的路径契约](../../CLAUDE.md)：改名会连锁打断脚本、launch、CMake、测试和已部署的
Xavier 路径，属于需要单独排期 + 部署窗口的高风险动作，不在本文件处理范围内。

## 四个类别

| 类别 | 含义 | 判断标准 |
| --- | --- | --- |
| 机载 | 部署到 Xavier / 真机上运行的代码 | 会出现在 `deploy/` 打包清单、`setup_catkin_ws.sh` 链接、`systemd` 自启里 |
| 上位机 | 在操作员 Windows 机器上运行的代码 | 随 `host_ui/packaging/` 桌面版一起打包发布 |
| 离线评测 | 不在任何一端常驻运行，只在本地跑一次拿结论的脚本、基准、证据 | 输出是报告/账本/测试数字，不产生运行时副作用 |
| 文档 | 人读的说明、设计、验收记录 | 不被代码 `import`，但可能被代码按固定路径读取（见 `docs/acceptance/`） |

顶层之外还有一类**工程支撑**（`scripts/`），不属于以上四类：它负责环境检查、catkin 链接、离线回归入口，
机载和上位机两条链路都会用到，但没有单独的部署产物身份，单独占一格，不硬塞进四类。

## 完整映射表

| 目录 | 类别 | 锚点 / 约束 | 备注 |
| --- | --- | --- | --- |
| `lite2_sim/` | 机载 | `scripts/setup_catkin_ws.sh` 链接进 catkin `src/`；`ros1_dynamic_mapping` 必须在 `lite2_sim/` 内（CMake 引用 `../hardware`） | 名字带 "sim" 是历史遗留，实际内容以机载运行时/硬件桥接为主；改名见「未决事项」 |
| `lite2_sim/onboard/`、`lite2_sim/hardware/`、`lite2_sim/launch/`、`lite2_sim/config/`、`deploy/lite2_autostart/` | 机载 | 部署根必须包含 `lite2_sim/hardware`、`deploy/lite2_autostart`、`host_ui/config.json` | |
| `ros1_ws/src/` | 机载 | **此前不在 CLAUDE.md 路径契约表里**，本次补入：经 `scripts/setup_catkin_ws.sh` 符号链接暴露给 catkin，Xavier 上必须保持工作区根直接子目录 | 含 `cmu_lite2_bridge/`、`vendor/Lite3_SLAM/`、`vendor/cmu_exploration/`，见 CMU 备选轨文档 |
| `host_ui/` | 上位机 | `host_ui/app/paths.py:13` 根锚点；必须与 `lite2_sim/` 同级 | `web/`、`maps/`、`packaging/` 都在这条链路下 |
| `navigation_benchmark/acceptance/`、`p5_real_bag/`、`p6_onboard/` | 离线评测 | 脚本用 `parents[2]` 定位根 | 真机录包回放、部署与验收脚本，被 `host_ui` 或测试直接引用，不能整包外迁 |
| `navigation_benchmark/results/` | 离线评测（证据） | 本次新补归类：不是构建产物，是冻结验收账本与证据快照（见 `navigation_benchmark/README.md`）；`terminal_data/`、`*.zip` 已在 `.gitignore` 排除 | 之前完全没进任何契约/索引表 |
| `research/` | 离线评测 | `check_environment.py`、bundle 构建器、测试直接引用 | 视觉权重/夹具、建图回放配置，都是离线复现输入，不是运行时依赖 |
| `docs/` | 文档 | `docs/acceptance/` 是代码读取的证据路径，**不要改名** | |
| `scripts/` | 工程支撑 | `check_environment.py` 用 `parents[1]` 定位根 | 单独一类，见上 |
| `tmp/` | （不归类） | 已在 `.gitignore:43` 屏蔽，未被 git 跟踪 | 临时/scratch 目录，不算源码分类的一部分 |
| `dist/`（如存在） | （不归类） | 不在 git 里（`.gitignore` 已忽略），是冻结部署产物 | 工程支撑的**产物**，不是源码位置 |

## scan_mujoco 已移除

CLAUDE.md / 根 README.md 此前把 `navigation_benchmark/scan_mujoco/` 列为 4 个子包之一（含
`scan_race_benchmark.py`、`audit_flat_observation_coverage.py`）。核实结果：

- `scan_mujoco/` 整个目录（含 `__init__.py` 等 10 个文件）已在提交 **`2745bd2`（2026-11-29）** 中删除，
  符合"官方 MuJoCo 仿真不在本仓库"的边界——不是部分迁出，是整体移除。
- `navigation_benchmark/` 现在实际是 **3 个脚本子包**（`acceptance/`、`p5_real_bag/`、`p6_onboard/`）
  加一个证据目录 `results/`，不再引用任何 MuJoCo 可执行脚本。
- `acceptance/p3_1_finalize.py` 里仍出现 "MuJoCo" 字样，经核实是**历史验收报告正文/字符串**
  （如引用 `.venv-mujoco` 跑过的一次回归记录），不是当前代码 `import` 或调用；`p6_core_parity.py` 里
  的一句 "No ROS, SDK, actuator or MuJoCo process is imported" 是**反向断言**（明确说没依赖）。
  两处都不属于"仓库里还有 MuJoCo 依赖"，按证据分级约定**不改动**历史正文内容。

## 归类规则（新增内容时适用）

1. 会随 `deploy/` 打包上机、或被 `setup_catkin_ws.sh` 链接的 → **机载**。
2. 进 `host_ui/packaging/` 桌面版、或操作员在 Windows 本地跑的进程 → **上位机**。
3. 本地跑一次出报告/账本、不进任何常驻链路的 → **离线评测**；若是运行产出的证据/账本，参考
   `navigation_benchmark/results/` 的做法（证据本体入库，中间大文件走 `.gitignore`）。
4. 纯说明性内容 → `docs/`，按 `docs/README.md` 现有分节放，不要新开顶层目录去装文档。
5. **不要新增顶层目录**，也不要给现有顶层目录套一层父目录——`parents[1]`/`parents[2]` 锚点和
   launch/CMake 引用按"工作区根的直接子目录"假设写死，套一层会让这批锚点全部错位，且需要重新走
   真机部署验收。新内容放进上表已有目录的子路径里。

## 未决事项（本次不处理，需要单独决策 + 部署窗口）

- `lite2_sim/tools/`、`lite2_sim/tests/`、`lite2_sim/scripts/` 严格按类别判断更像"离线评测/工程支撑"
  而非"机载"，但物理迁移要同时改 bundle 构建器、`replay_navigation.py` 的发布路径和
  `check_environment.py`，风险与改名同级，暂缓。
- `lite2_sim/` 这个名字本身（带 "sim"，实际是机载生产代码）造成的误导，见前一轮讨论：建议走
  "先加别名 + 双路径检测 → 全量离线回归 → 下个部署窗口真切路径"两步，不在本次范围。

## 与 CLAUDE.md 的同步关系

本表是 CLAUDE.md「路径契约」章节的展开版；两处如不一致，**以 CLAUDE.md 为准**（它是代码约定，
本文件只是把它按类别重新排列便于查阅）。`ros1_ws/src/`、`navigation_benchmark/results/` 两条本次
同步补入 CLAUDE.md 路径契约表。
