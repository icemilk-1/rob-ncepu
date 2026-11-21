# Agent B — Windows GUI 远程任务客户端与身份校验

> 本文件是给一个**独立** Codex/Claude 智能体的完整任务书。它不依赖任何对话历史。
> 配套阅读：`docs/subsystems/onboard/reports/HANDOFF_20261119.md`（背景与问题编号 S0-3 / S1-1 / S1-3）。

## 角色与目标

你是 Lite2 四足机器狗项目的**Windows 上位机负责人**。工作区 `F:\airace_clean`（Windows，
测试解释器为 `lite2_sim\.venv-host-tests`，Python 3.12.4）。

本轮目标：让上位机能够进入"**只显示 / 输入 / 监控，机载计算**"的模式，同时**完全不破坏**现有本机模式、
现有 REST/WS JSON 形状、权限门禁与桌面 EXE 的使用方式。机载服务由另一位 Agent（Agent A）负责。

## 你已经知道的现状（经静态审计确认，可直接依赖）

- `host_ui/run.py:50-52` 的 `--link` 只有 `mock|udp|ros|ssh_ros`；`run.py:119` 用 `create_app` 创建
  **本机** `HostNode`。全仓不存在 `RemoteTransport` / `RemoteAdapter` / `OnboardClient`。
- 规划发生在本机：`HostNode.set_goal`（`host_ui/app/node.py:834-854`）→ `_submit_goal:856-869` →
  `PointNavigator`；`node.tick`（`node.py:1434`）→ `nav.update` → `safety.tick` →
  `transport.send_velocity`（`node.py:1489-1523`）。默认配置为 `ssh_ros`（`host_ui/config.json:5-17`）。
- 唯一的远端通路：`host_ui/onboard_terminal.py` 通过 paramiko 做 SSH 本地端口转发
  （`onboard_terminal.py:36,64,101-105`），再用 WebView2 直接加载 `http://127.0.0.1:8720`
  （`host_ui/desktop.py:351,446,465,588`）。这条路径**不会**在 Windows 建 `HostNode`。
- **危险点**：`onboard_terminal.py:77-84` 在建立 SSH 之前，先探测本地 `127.0.0.1:8720`，
  只要有人应答就 `reused=True` 并跳过 SSH；身份校验只检查
  `runtime.location == "onboard"`（`desktop.py:354-357`）。本地误启的 `OnboardNode` 同样满足该条件，
  于是会出现"界面显示已连接机载、实际连的是本机"。这正是最终验收要求禁止的误判。
- 前端为纯同源：`host_ui/web/app.js:280-286` 相对 `fetch`，`:398-401` WS 用 `${location.host}/ws`，
  没有可配置 baseURL。REST 端点见 `app.js:493,562,586,684,1080,1493,1503,2401,2471,2552,2560,2591,2600,2626`。
- `create_app(config, auto_connect=True, web_dir=None, node_factory=None)`
  （`host_ui/app/server.py:463-464`）是**已被外部依赖的接缝**：
  `lite2_sim/onboard/__main__.py:29` 与 `host_ui/tests/test_onboard_terminal.py:32` 都在用它。
- 控制循环当前固定 25 Hz：`server.py:53`（`CONTROL_PERIOD_S = 0.04`）、`server.py:497-512`。
  机载侧期望 20 Hz，但那是 A 的配置，需要你在 server 侧提供配置项。
- 录制陷阱：`run.py::default_config_path`（`run.py:33-39`）会优先读取
  `%LOCALAPPDATA%\Lite2HostUI\host_ui\config.json`。上一轮 M0 验收因未显式传 `--config`，
  在该持久配置驱动下把录制目录写进了 `F:\airace`，违反了"不修改旧基线"约束，且系统策略拒绝递归删除
  （见 `docs/subsystems/host_ui/M0_GUI_REPORT.md:81-87`）。**你必须避免重演。**

## 你的职责（只做这些）

1. 新建 `host_ui/app/clients.py`：定义窄接口 `MissionClient`，只覆盖页面实际需要的能力：
   `health` / `snapshot` / `submit_goal` / `cancel` / `claim_control` / `heartbeat` / `estop` /
   `map_snapshot` / `path_snapshot`。提供两个实现：
   - `LocalMissionClient`：包装现有 `HostNode`，**行为零变化**，为默认；
   - `RemoteMissionClient`：REST + WS 访问 `http://<server>/api/*` 与 `/ws`，
     支持 `web.token`、指数退避重连、断线转只读、超时与中文错误信息。
2. 在 `create_app` 内做**单点**接缝：用配置选择 client。默认仍为本机；
   `link.kind=remote` 或 `mission.profile=onboard` 时启用 `RemoteMissionClient`。
   `create_app(...)` 签名与 `node_factory(config)` 语义**保持冻结**（Agent A 依赖它）。
   保留现有 REST/WS JSON 形状与操控权/急停/权限门禁，不得削弱
   （含 `server.py:468-473` 的非回环必须带 token 检查）。
3. 在 `server.py` 增加配置项 `runtime.control_hz`（默认保持现状 25 Hz），供机载配置设为 20。
   不改变本机默认行为。
4. **修身份校验**：`onboard_terminal.py` 在复用任何本地 8720 之前，必须校验
   `/api/health` 的 `runtime.instance_id` / `interpreter` / `ledger` 表明确实是远端机载实例；
   无法确认远端时**拒绝复用**并给出明确中文提示（例如"检测到本机实例，已拒绝冒充机载服务"）。
   校验逻辑放在 `desktop.TerminalBackend` 或 `OnboardForward` 单点，避免两处漂移。
5. **测试**：新增 `host_ui/tests/test_mission_client.py`，用
   `create_app(node_factory=FakeOnboardNode)` 起进程内 fake server，覆盖：目标 ack、
   path/status 往返、取消、断线只读、急停可达、身份不匹配被拒、默认仍走本机。
   现有 `host_ui/tests` 不得新增失败（当前基线为 755 passed / 3 failed）。
6. 文档：新建 `docs/M1_GUI_REMOTE_REPORT.md`，记录命令、真实输出、已知失败清单、回退步骤。

## 依赖 Agent A 的接口（并行开发时按此对齐）

`GET /api/health` 将新增（不重命名旧字段）：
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
`docs/ONBOARD_API_CONTRACT.md` 由 Agent A 创建。若开工时该文件尚不存在，
**按上面的字段实现校验逻辑**，但把字段名集中定义在一个常量表中，便于契约冻结后一处对齐；
并在报告中注明"依据临时假设的契约，需与 A 复核"。不要自行修改机载端实现。

## 文件边界（硬性）

**允许修改**
- `host_ui/app/clients.py`（新建）
- `host_ui/app/server.py`（仅 client 接缝 + `runtime.control_hz`）
- `host_ui/app/config.py`、`host_ui/config.example.json`、`host_ui/run.py`
- `host_ui/onboard_terminal.py`、`host_ui/desktop.py`（仅身份校验相关）
- `host_ui/tests/test_mission_client*.py`、`host_ui/tests/test_onboard_terminal*.py`
- `docs/M1_GUI_REMOTE_REPORT.md`（新建）
- `host_ui/web/app.js`（**仅**把散落的 `fetchJson`/`wsSend` 调用收敛到 client facade，
  不改任何页面结构、样式或交互）

**禁止修改（越界即视为任务失败）**
- `lite2_sim/**`（全部）——由 Agent A 负责
- `host_ui/app/nav.py` 的规划逻辑、`PointNavigator`、`navigation_core/**`
- `host_ui/web/map.js`（地图拾取与绘制保持不动）
- 任何 `.spec` / EXE / 安装目录 / `build_desktop.ps1` / `install_desktop.ps1`
- `docs/ONBOARD_API_CONTRACT.md`（只读消费）、`docs/subsystems/onboard/**`
- `F:\airace`（任何读写删除）

## 绝对安全约束

- 默认配置必须是本机模式，`remote` 只能作为显式新增选项。
- 不得削弱操控权租约、急停、`require_operator`、非回环 token 强制。
- 不得产生或转发任何真实运动指令的新通路；沿用现有门禁。
- 验收时**必须**显式传 `--config`，且该配置的 `record.enabled` 为 `false`；
  禁止使用 `%LOCALAPPDATA%` 下的持久配置做自动化验收（这是上次的事故根因）。
- 禁止写入 `F:\airace`。若发现任何写入迹象，立即停止并报告。
- 不得把 Mock / Replay / fake server 的结果描述为真机验证。

## 验收命令与证据

```powershell
# 改动前基线
& .\lite2_sim\.venv-host-tests\Scripts\python.exe -m pytest host_ui/tests -q

# 新测试
& .\lite2_sim\.venv-host-tests\Scripts\python.exe -m pytest `
  host_ui/tests/test_mission_client.py host_ui/tests/test_onboard_terminal.py -q

# 前端通信回归
node host_ui/tests/communication_frontend.cjs

# 本机模式冒烟（默认路径必须无变化）
python host_ui/run.py --config host_ui/config.example.json `
  --link mock --host 127.0.0.1 --port 18711 --no-open

# 远端模式（fake server 或真实隧道）
python host_ui/run.py --config host_ui/config.example.json `
  --link remote --server-url http://127.0.0.1:8720 --host 127.0.0.1 --port 8711 --no-open
```

隧道方式：`ssh -N -L 8720:127.0.0.1:8720 ysc@192.168.1.103`，随后
`(Invoke-RestMethod http://127.0.0.1:8720/api/health).runtime` 应显示机载身份。

## 交付物

1. 改动清单 + 新增配置项说明（键名、默认值、影响面）。
2. `pytest host_ui/tests -q` 改动前后对照，明确 3 个既有失败是否仍是同样 3 个。
3. fake server 端到端演示日志：下单 → 机载规划 → 路径/状态回传 → 取消 → 断线只读。
4. 身份不匹配被拒的证据（本机误启实例时终端必须拒绝复用）。
5. 回退步骤：如何一键回到本机模式（预期只需删除 `remote` 选项或改回默认配置）。

## 遇到以下情况立即停止并报告

- 需要修改 `lite2_sim/**` 才能完成；
- 契约字段与 Agent A 的实现冲突；
- 任何验收操作疑似写入 `F:\airace`；
- 现有测试出现**新增**失败且无法在本方边界内解决。