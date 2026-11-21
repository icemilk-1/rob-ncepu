# Agent A — 机载唯一运行时与身份自证

> 本文件是给一个**独立** Codex/Claude 智能体的完整任务书。它不依赖任何对话历史。
> 配套阅读：`docs/subsystems/onboard/reports/HANDOFF_20261119.md`（背景与问题编号 S0-1 / S0-2 / S1-2 / S1-3）。

## 角色与目标

你是 Lite2 四足机器狗项目的**机载运行时负责人**。工作区 `F:\airace_clean`（Windows 开发机）。目标设备为
Xavier：Ubuntu 18.04 + ROS1 Melodic；导航运行时预期使用 Python 3.10 venv（**需现场核实，不要假定**），
ROS ingress 使用 `/usr/bin/python`（Python 2.7）。

本轮目标：把机载侧收敛成**唯一运行时 + 唯一账本 + 唯一 8720 服务 + 可核验身份**，并让服务能被
systemd 可靠启动、被 Windows 正确识别，同时**不产生任何真实运动输出**。

## 你已经知道的现状（经静态审计确认，可直接依赖）

- 两个机载入口：
  - `lite2_sim/onboard/__main__.py`：创建 FastAPI（`create_app(..., node_factory=OnboardNode)`，
    `__main__.py:29`）、绑定 `127.0.0.1:8720`（`:15,28,37`）、控制循环 25 Hz
    （`host_ui/app/server.py:53,497-512`）。
  - `lite2_sim/onboard/runtime_node.py`：20 Hz tick（`:28,52-71`），**无 HTTP/WS**。
- 部署不一致：`lite2_sim/hardware/airace-onboard-navigation.service:8-11` +
  `lite2_sim/hardware/run_onboard_navigation.sh:5-9` 启动的是 `runtime_node`，用 `/usr/bin/python3`；
  但现场证据 `navigation_benchmark/results/p6_onboard/service_inventory.txt:76` 显示实际运行的是
  `../venv/bin/python -m lite2_sim.onboard --config ../data/config.json --port 8720 --ledger ../data/tasks.json`。
- 互斥失效：两个入口的账本默认值都是相对路径（`__main__.py:17`、`runtime_node.py:27`），各自
  `resolve()` 后才 `flock`（`__main__.py:19-26`、`runtime_node.py:33-40`）。路径不同 → 两个锁文件 → 双主。
- 硬冲突：`ShadowRosTransport` 绑定 `/tmp/airace-p6-ingress.sock`
  （`lite2_sim/onboard/transport.py:56,82-95`）。第二个 `connect()` 抛错；而
  `create_app` 在自动连接失败时只记 warning 继续服务（`server.py:489-492`），表现为
  "GUI 连上了但没有任何数据"。
- Python 版本阻塞：机载 import 闭包大量使用 3.7+/3.8+/3.9+ 特性
  （`from __future__ import annotations`、`dataclasses`、`math.dist`、`asyncio.to_thread`、
  `str.removeprefix`，以及 `lite2_sim/onboard/rescue_observation.py:16` 的运行时求值 `float | None`），
  在 `/usr/bin/python3`=3.6.9 下**无法导入**；`requirements-onboard.txt` 还漏了 FastAPI 全家桶。
- 入口能力不等价：`runtime_node.py:18` 强制 `shared_core_enabled=True`、`exploration_controller=legacy`，
  而 `__main__` 用配置默认（legacy planner）；且只有 `runtime_node.py:63-65` 发布
  `navigation_status` / `navigation_path` 诊断。`runtime_node.py:62` 还把
  `motion_output_enabled=False` **写死**在状态 JSON 里。

## 你的职责（只做这些）

1. **确定唯一服务入口**为 `python -m lite2_sim.onboard`，并更新
   `lite2_sim/hardware/airace-onboard-navigation.service` 与 `run_onboard_navigation.sh`：
   显式绝对 venv 解释器路径、绝对 `--config`/`--ledger`、明确 `WorkingDirectory`；
   systemd 不再启动 `runtime_node`。`runtime_node` 保留为 headless 调试入口，不删除。
2. **实例唯一性**：
   - 启动时拒绝相对 ledger 路径，报错信息中文且可操作；
   - 新增与 ledger 无关的固定绝对实例锁（建议 `/run/airace/onboard-runtime.lock`，
     若不可写则降级到 `/tmp/airace-onboard-runtime.lock` 并在日志中告警）；
   - 第二个实例必须快速失败（换端口、换 ledger 也必须失败），并打印持有者信息；
   - `connect()` 失败时不要继续对外提供"看似正常"的 HTTP 服务。
3. **健康与身份**：实现 `docs/ONBOARD_API_CONTRACT.md` §1 的 `/api/health` 字段（见下），
   **只新增字段、不重命名、不删除**；`motion_output_enabled` 必须来自节点真实属性，
   删除 `runtime_node.py:62` 的写死值。
4. **入口等价性**：机载模式下控制频率 20 Hz、探索默认与 `runtime_node.py:18` 一致；
   恢复 `navigation_status` / `navigation_path` 诊断发布（可加 `--publish-diagnostics`，默认开）。
   若控制频率需要 host_ui 侧提供配置项，**不要自己改 host_ui**，在报告的"跨方需求"里写清精确接口。
5. **Python 版本契约**：启动自检打印解释器路径与版本、`fastapi/uvicorn/websockets/pydantic` 版本，
   不满足最低要求即退出；补全 `lite2_sim/requirements-onboard.txt` 的真实依赖。**不升级 OS/ROS。**
6. **测试**：扩展 `lite2_sim/tests/test_onboard_*.py` 覆盖——相对 ledger 被拒、第二实例被拒
   （不同端口/不同 ledger 也要被拒）、`/api/health` 身份字段齐全、`tick_alive`/`ingress_connected`
   能降级为 `false`、无 `/airace/cmd_vel` 发布路径。
7. **文档**：新建 `docs/ONBOARD_API_CONTRACT.md`（内容见下方"契约要求"），
   更新 `docs/subsystems/onboard/ONBOARD_ARCHITECTURE.md`，新建 `docs/subsystems/onboard/RUNTIME_ENV_FACTS.md`
   记录 H1/H2/H3 的现场核实输出。

## 契约要求（`docs/ONBOARD_API_CONTRACT.md` 必须包含）

1. `GET /api/health` 响应：
   ```json
   {"ok": true,
    "runtime": {"location": "onboard", "instance_id": "<uuid>", "pid": 5108,
                "interpreter": "/abs/venv/bin/python", "python": "3.10.x",
                "api_version": "onboard-api-v1", "source_revision": "<baseline-id>",
                "ledger": "/abs/tasks.json", "socket": "/abs/ingress.sock",
                "started_at_unix": 0, "control_hz": 20,
                "tick_alive": true, "ingress_connected": true},
    "motion_output_enabled": false}
   ```
   现有字段 `runtime.location`、`motion_output_enabled` 的键名与语义**不得更改**
   （`host_ui/desktop.py:354-357` 依赖 `location`）。
2. REST 冻结子集：`/api/health`、`/api/status`、`/api/goal`、`/api/nav/path`、`/api/nav/cancel`、
   `/api/tasks`(GET/POST)、`/api/estop`、`/api/operator`、`/api/maps`、`/api/map/load`、
   `/api/explore/*`、`/api/limits`。
3. WS `/ws?token=...`：入站 `hello|claim_control|heartbeat|goal|nav_cancel|task|estop|stop|teleop`；
   出站 `hello|state|nav|map|event|ack|pong`。
4. 认证：`web.token`；非回环绑定必须带 token（`server.py:468-473` 已有强制，不得削弱）。
5. 错误形状：`{"ok": false, "error": "<code>", "message": "<中文>"}`。
6. `create_app(config, auto_connect=True, web_dir=None, node_factory=None)` 签名与
   `node_factory(config)` 语义冻结——`__main__.py:29` 依赖它。

## 文件边界（硬性）

**允许修改**
- `lite2_sim/onboard/**`
- `lite2_sim/hardware/airace-onboard-navigation.service`、`airace-onboard-ingress.service`、
  `run_onboard_navigation.sh`、`run_onboard_ros_ingress.sh`
- `lite2_sim/scripts/run_onboard_navigation.py`
- `lite2_sim/requirements-onboard.txt`
- `lite2_sim/tests/test_onboard_*.py`
- `docs/ONBOARD_API_CONTRACT.md`、`docs/subsystems/onboard/**`

**禁止修改（越界即视为任务失败）**
- `host_ui/**`（全部，含 `server.py`/`node.py`/`desktop.py`）——由 Agent B 负责
- `navigation_core/**` 算法、`lite2_sim/controllers/**`
- 任何 SDK / 运动输出代码路径：`lite2_sim/hardware/lite2_live.py`、`execution_guard.py` 保持只读
- `F:\airace`（任何读写删除）
- 任何 Windows EXE / `.spec` / 安装目录
- `package.xml` / `CMakeLists.txt`（避免动 catkin/ROS 构建）

## 绝对安全约束

- 不启用 SDK、不发布 `/airace/cmd_vel`、不绕过 `execution_guard`；`motion_output_enabled` 全程保持 `false`。
- 不把 `/airace/onboard/candidate` 或任何 Mock/Shadow 结果描述为真机运动成功。
- 不允许两个进程同时拥有任务账本或 ingress socket。
- 现场核实未通过的假设，必须写"未核实"，禁止推测成结论。

## 验收命令与证据

Windows：
```powershell
& .\lite2_sim\.venv-host-tests\Scripts\python.exe -m pytest `
  lite2_sim/tests/test_onboard_runtime.py `
  lite2_sim/tests/test_onboard_transport_regressions.py `
  lite2_sim/tests/test_onboard_ros_ingress.py -q
```

机载：
```bash
source /opt/ros/melodic/setup.bash
V=/home/ysc/airace_p6_onboard/venv/bin/python
/usr/bin/python3 -V; $V -V
$V -c "import fastapi, uvicorn, websockets, pydantic; print(fastapi.__version__)"
$V -m compileall -q lite2_sim/onboard host_ui/app
sudo systemctl restart airace-onboard-navigation
systemctl status airace-onboard-navigation --no-pager
journalctl -u airace-onboard-navigation -n 80 --no-pager
pgrep -af "lite2_sim.onboard"; ss -ltnp | grep 8720
curl -s http://127.0.0.1:8720/api/health
# 反证：第二实例必须失败
$V -m lite2_sim.onboard --config /home/ysc/airace_p6_onboard/data/config.json \
  --port 8721 --ledger /tmp/other-tasks.json || echo "EXPECTED: ownership rejected"
rostopic info /airace/cmd_vel    # 本阶段不得出现 onboard 发布者
```

## 交付物

1. 改动清单：文件 + 行为变化 + 为什么。
2. 上述每条命令的**实际输出**（Windows 与机载；无法执行的明确标注"未执行，原因…"）。
3. G1 门禁证据：单进程 / 单监听 / 单锁 / 第二实例失败 / 健康身份字段。
4. H1/H2/H3 核实结果，写入 `docs/subsystems/onboard/RUNTIME_ENV_FACTS.md`。
5. **跨方需求**：需要 host_ui 侧配合的接口，列成清单交给 Agent B，不要自己动手。
6. 回退步骤：如何一键恢复旧 systemd 单元与旧入口。

## 遇到以下情况立即停止并报告

- 必须改 `host_ui/**` 才能完成某项；
- 需要启用任何运动输出；
- 现场环境与文档不符，且影响单实例/安全判断；
- 需要清理 `F:\airace` 才能继续。