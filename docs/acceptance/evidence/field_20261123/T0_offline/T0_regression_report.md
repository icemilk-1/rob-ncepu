# T0 离线回归基线（辅助2号，2026-11-23）

- 会话：辅助2号 `airace-clean-fb`（id `dc2043`），受总管分派
- 命令：`python scripts/test_offline.py`（工作目录 `f:\airace_clean`，PowerShell，Windows 11）
- 原始输出：`test_offline_raw.txt`（本目录，逐字节未编辑；含 ruff / 两套 pytest / performance / 前端 .cjs / coverage report 全部）
- 分级：**OFFLINE-ONLY**（Windows + 本机 Anaconda Python，无真机、无 ROS、无 WSL 机载链路）

## 1. 结论：与 C9 canonical 基线逐项一致，退出码 0，0 失败

| 阶段 | 本次结果 | 基线（协作板 §3 C9） | 判定 |
| --- | --- | --- | --- |
| `ruff check host_ui lite2_sim scripts onboard_lite` | All checks passed! | 无告警 | **一致** |
| `host_ui/tests`（`-m "not performance"`） | **838 passed, 1 skipped, 1 deselected**，50.84 s | host 838 / 1 skip | **一致** |
| `lite2_sim/tests`（`-m "not performance"`） | **401 passed, 8 skipped**，39.09 s | lite2 401 / 8 skip | **一致** |
| `host_ui/tests`（`-m performance`） | 1 passed, 839 deselected，1.76 s | 未单列 | 记录 |
| 前端 `*_frontend.cjs`（node） | 6 个脚本全部 checks passed | 前端 4 passed（FREEZE-4 期） | 数量增加，见 §3 |
| `coverage report` | TOTAL 16411 stmts / 4006 miss / **76%**，5 files skipped due to complete coverage | 覆盖 76% | **一致** |
| 进程退出码 | **0** | exit 0 | **一致** |

### 1b. 第四次复跑出现 1 个失败：已按交叉干扰定性，不记 flake

**先说清范围**：上表 §1 与 §1a 的三次运行（约 20:35–21:05 之间起跑）确实 **0 失败**，因此那三次不进入失败定性流程；下面的失败发生在**第四次**复跑，是另一个时间窗口，不能反过来污染前三次的结论，也不能把四次混成一句"全绿"。

21:11 起跑的第四次全量复跑（`test_offline_rerun4_after_hotfix.txt`）**没有通过**：

```
FAILED host_ui/tests/test_mock_transport.py::test_mock_runs_two_seconds_with_map_and_motion
E   assert 0.0381 > (-0.0004 + 0.05)
1 failed, 838 passed, 1 skipped, 1 deselected in 63.75s
EXITCODE_OF_TEST_OFFLINE=1
```

且因 `test_offline.py` 用 `check=True` 串行执行，host 套件一失败就中断，**lite2_sim 套件当轮根本没跑**，所以那一轮没有 lite2 计数可报。

排查过程与定性（按总管要求：先查共用工作树干扰，复跑后再定性，不得直接记 flake）：

1. **失败机理是计时幅度不足，不是逻辑破坏**：该用例用 `time.sleep(1.6)` + `send_velocity(0.3, 0.25)` 做 wall-clock 积分，期望 x 至少推进 0.05 m；当轮实测推进 0.0385 m——**方向正确、幅度低于阈值**，属对 CPU 负载与调度抖动敏感的计时断言。
2. **当轮确有并发源码写入与并发测试**（归因已修正）：失败时段（21:05–21:17）其它动作在改 `host_ui/app/config.py`(21:07:59)、`host_ui/app/nav.py`(21:05:59，补丁作者侧写入，辅助1号已确认非其本地动作)、`host_ui/config.json`(21:10:47)、`host_ui/config.example.json`(21:10:48)、`host_ui/tests/test_node_facade_contract.py`(21:10:49)、`host_ui/tests/test_shared_goal_tolerance.py`(21:06:08)、`lite2_sim/onboard/runtime.py`(21:07:41)、`lite2_sim/onboard/nav2_suggestion.py`(21:07:31)、`lite2_sim/tests/test_nav2_suggestion.py`(21:08:06)。**关于 `host_ui/maps/` 的 15 个新目录，我先前写成"其它会话在生成地图产物"是不准确的**：核对 `host_ui/app/mapping_control.py:226`，`mapped_%Y%m%d_%H%M%S` 目录是**保存地图动作的正常产物**，也就是**并发运行的测试自己写的**（总管侧回归与本会话回归都会计入）。因此干扰源应表述为"**同期存在多个 pytest/回归会话在跑，叠加源码正在被编辑**"，而不是有人手工产图。
3. **单点复跑三连通过**：紧接着单独跑该 node ID 三次，`1 passed in 2.04s / 2.02s / 2.03s`，rc 全 0——与"负载干扰"一致，与"该用例逻辑坏了"不一致。
4. 定性结论：**共用工作树的并发执行干扰（计时型用例在负载下欠推进）**，不计为产品缺陷、也不记 flake。全量第五次复跑在低并发窗口执行，结果见 §1c。
5. 遗留建议（属计时测试治理，本会话无权改）：该用例依赖真实 sleep 积分，在共享工作树/CI 高负载下容易假失败，宜改为可控步进的虚拟时钟（但必须仍走公开 API，不得手工设内部时钟——见 [[project_airace_shared_worktree]] 的测试纪律）。

### 1c. 第五次复跑（低并发窗口）：全绿，并确认新基线代次

21:21 完成的 `test_offline_rerun5_quiet.txt`（同机、同命令，退出码落盘）：

- ruff：`All checks passed!`
- host_ui：**839 passed / 1 skipped / 1 deselected**（50.85 s）
- lite2_sim：**408 passed / 8 skipped**（40.20 s）
- performance：1 passed / 840 deselected
- 前端 6 个 `.cjs` 全通过
- coverage TOTAL 16434 stmts / 4002 miss / **76%**
- `EXITCODE_OF_TEST_OFFLINE=0`
- 该轮 `test_mock_runs_two_seconds_with_map_and_motion` **通过**，与 §1b 的干扰定性一致。

**结论修正为一句可比对的话**：本机五次运行里，**第 1/2/3/5 次全绿，第 4 次出现 1 个计时型用例假红**；第 5 次的计数（839/408）与总管 21:17 通报的新基线**逐项吻合**，我这边予以确认，不再当作口头数。

### 1d. 基线三世代表（供后来者对数，勿跨代判回归）

| 代次 | host_ui | lite2_sim | 覆盖 | 对应源码状态 | 出处 |
| --- | --- | --- | --- | --- | --- |
| G1（RACE 前） | — | 381 / 8 skip | 75% | `FREEZE-C1C2-20261122-4`（加速度 v4 + 地图周期重建） | 协作板 FREEZE-4 离线结果行 |
| G2（RACE 后） | 838 / 1 skip | 401 / 8 skip | 76% | C9 canonical，RACE 纯模块 + runtime 接线入库 | 协作板 C9；本目录 `test_offline_raw.txt`、`skip_reasons.txt`、`test_offline_rerun_with_exitcode.txt` |
| **G3（目标吸附热修后，当前）** | **839 / 1 skip** | **408 / 8 skip** | 76% | `nav.py ac10bd9a…`（`goal_snap_allow_blocked` 有界重瞄）+ `test_shared_goal_tolerance.py`/`test_nav2_suggestion.py`/门面契约等新增与更新（约 7 个新用例） | 本目录 `test_offline_rerun5_quiet.txt`；协作板 `FIELD-HOTFIX-GOALSNAP-20261123` |

按代次看增量：G2→G3 host +1、lite2 +7，与"7 个新 nav2/共享容差测试"的量级吻合，**不是回归**。下一会话若在 G3 源码状态上读出 838/401，反而要怀疑没拿到热修后的文件。

### 1a. 退出码落盘复跑（总管 T0b #6 要求，第三次独立运行）

`test_offline_rerun_with_exitcode.txt` 是同机第三次完整运行，且把退出码写进了日志本身（首跑日志只有工具侧记录，未含退出码——总管指出后补做）：

- `All checks passed!`（ruff）
- host_ui **838 passed / 1 skipped / 1 deselected**（61.12 s）
- lite2_sim **401 passed / 8 skipped**（50.16 s）
- performance **1 passed / 839 deselected**（1.89 s）
- 前端 6 个 `.cjs` 全通过
- coverage TOTAL 16411 / 4006 / **76%**
- 末行 `EXITCODE_OF_TEST_OFFLINE=0`

三次独立运行（约 100 s / 45 s / 112 s 不等耗时）计数完全一致 ⇒ 基线**可复现**，退出码 0 现已有落盘出处，不再是报告转述。

## 2. 环境事实（含我自己的一个检查失误）

- Python 3.12.4（Anaconda，MSC v.1929 64 bit）；`paramiko` / `coverage` / `ruff` 均在。
- Pillow：**发行包名是 `Pillow`，我第一次用 `pip show PIL` 探测，误报 MISSING**。实际 `import PIL` 正常。更正后事实如下：
  - `pip show Pillow` → `Name: pillow, Version: 12.3.0`
  - `python -I -c "import PIL; print(PIL.__version__)"` → `10.3.0`
  - 两者不一致，说明环境里有两套 Pillow（pip 元数据 12.3.0 与实际导入 10.3.0 不同源，疑似 conda 侧的 10.3.0 在 `sys.path` 上优先）。影响：`navigation_core/artifacts.py` 顶层 `from PIL import Image, ImageDraw` 能成功，回归未受影响；但若哪天有代码依赖 Pillow 11+/12 的 API，会在本机以 10.3.0 静默通过或失败。**记为环境风险，未改动任何东西**（本会话无环境/源码写权限）。
- 依赖需求文件：`requirements-test.txt`（`-r lite2_sim/requirements-onboard-dev.txt`、paramiko、coverage、ruff、Pillow、pywin32）。

## 3. 两条需要总管定级的观察

1. **协作板里同时存在两个 lite2 基线**：`FREEZE-C1C2-20261122-4` 记的是 `lite2_sim 381 passed / 8 skipped、覆盖 75%`，C9 行记的是 `lite2 401 / 8 skip、覆盖 76%`。本次 401/8/76% 命中 C9，且 381→401 = +20，与 C9 新增的 RACE 相关测试量吻合（`test_race_mission.py` 10 项 + runtime 接线等）。**不是回归，是基线代次不同**；建议在板上把这两行标成"RACE 前 / RACE 后"两代，避免下一个会话按 381 判异常。
2. **前端 .cjs 从 4 个变成 6 个**（新增 `Onboard auto-mapping display checks` 与 `Operator lease display checks` 之类）。同样属新增而非失败，但 canonical 行没记前端计数，建议补一句基线，否则将来计数变化会被当成缺陷。

3. **基线已到第三代（21:21 实测确认，请更新协作板 C9 canonical）**：热修后我第五次全量为 **host 839 / 1 skip、lite2 408 / 8 skip、覆盖 76%、exit 0**，与总管 21:17 通报逐项一致。协作板 C9 行仍写 `host 838/1、lite2 401/8`（G2），若不加世代标注，下一个会话会在 G3 源码上读出"+1/+7"的假异常。建议：C9 行标为 G2（RACE 后、吸附热修前），另起一行记 **G3 = FIELD-HOTFIX-GOALSNAP-20261123 后 839/408**；FREEZE-4 的 381/75% 保留为 G1。三世代表详见 §1d。
4. **计时型用例在并发负载下会假红**：见 §1b 的 `test_mock_runs_two_seconds_with_map_and_motion`（`assert 0.0381 > -0.0004 + 0.05`，单点三连跑 2.03/2.02/2.04 s 全过）。这类用真实 `time.sleep` 积分的用例不适合共用工作树并行跑；改造方向已写进 §1b 第 5 条（改虚拟时钟步进，但必须仍走公开 API，不许手工设内部字段）。

## 4. 跳过项（skip）身份核对

`skip_reasons.txt`（同环境、同 `-m "not performance"` 选择器，仅去掉 coverage 包裹以免与并行会话争用 `.coverage` 单一数据文件；两套测试**分两次 pytest 会话**跑，与官方脚本一致）实测 **9 个 skip 全部具名**：

| 套件 | 文件:行 | 原因 |
| --- | --- | --- |
| lite2_sim | `test_autostart_render.py:13` | requires Linux Bash |
| lite2_sim | `test_onboard_shadow_config.py:37` ×4 | WSL launcher 需要 Linux ext4 路径 |
| lite2_sim | `test_onboard_shadow_config.py:55` | 同上 |
| lite2_sim | `test_onboard_single_owner.py:11` | WSL/Linux Runtime integration |
| lite2_sim | `test_onboard_single_owner.py:19` | 同上 |
| host_ui | `test_navigation_real_data_replay.py:43` | 历史遥测存放在 checkout 之外（`AIRACE_REPLAY_TELEMETRY`） |

- 9 个 skip 全是 Linux/WSL 启动器与历史遥测依赖，**不涉及本次冻结范围、不涉及 RACE**，与协作板 FREEZE-4 里 e0 的 skip 核口径一致。
- 这次 `-rs` 采集同时构成**第二次独立复跑**：`lite2_sim 401 passed / 8 skipped`（22.64 s）、`host_ui 838 passed / 1 skipped / 1 deselected`（29.75 s），与首跑逐项相同 → 基线可复现，非偶然。

### 4a. 附带发现：两套测试的模块同名，合并跑必炸（记录给其他会话避坑）

我第一次图省事把 `lite2_sim/tests` 和 `host_ui/tests` 放进**同一个** pytest 会话加 `-rs` 采集跳过原因，直接撞车：

```
ERROR collecting host_ui/tests/test_vendor_protocol.py
import file mismatch:
imported module 'test_vendor_protocol' has this __file__ attribute:
  F:\airace_clean\lite2_sim\tests\test_vendor_protocol.py
which is not the same as the test file we want to collect:
  F:\airace_clean\host_ui\tests\test_vendor_protocol.py
HINT: remove __pycache__ / .pyc files and/or use a unique basename for your test file modules
```

- 定性：**我的调用方式错误，不是仓库缺陷、不是回归、不是 flake**。官方入口 `scripts/test_offline.py` 本来就分两次会话跑（`for suite in ("host_ui/tests", "lite2_sim/tests")`），所以 canonical 结果不受影响。
- 对协作的实际影响：任何人手工"合并跑一套命令取数"都会得到 collection error + 退出码 2，很容易被误读成测试挂了。跨会话共用同一工作树时，这类同名 `__pycache__` 状态还会互相污染。
- 建议（属内聚/耦合治理项，本会话无权改动）：`host_ui/tests/test_vendor_protocol.py` 与 `lite2_sim/tests/test_vendor_protocol.py` 同名，可改名或加 `__init__.py`/unique rootdir 约定。移交总管排期。

## 5. 本会话 T0 三项的边界声明

- 未碰机器人、未 SSH、未跑任何运动；未修改 `host_ui/app/`、`lite2_sim/` 下任何 `.py/.js/.json`（冻结窗口遵守）。
- 唯一写入的源文件：`docs/README.md` 的"当前状态摘要"一段（总管单独批准）。
- 证据与报告写入本目录 `docs/acceptance/evidence/field_20261123/T0_offline/`（辅助1号的 `field_20261123/` 既有文件未触碰）。
