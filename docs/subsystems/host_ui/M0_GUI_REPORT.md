# M0 — Windows GUI 可运行基线报告

- 日期：2026-11-19（Asia/Shanghai）
- 工作区：`F:\airace_clean`
- 范围：源码 GUI、mock 后端与 host_ui 最小回归；没有修改 host_ui 实现，没有进行真实控制。
- 保护状态：启动前 Git 状态仅显示上一阶段的 `docs/design/architecture_audit.md`、`docs/archive/migration_plan.md` 未跟踪；本轮没有修改 `terrain.py`、`test_navigation_session.py`、`lite2_sim/` 或任何 EXE。本轮仅创建本报告；最终状态另有 `docs/subsystems/onboard/reports/M0_ONBOARD_REPORT.md` 未跟踪文件，我没有创建或修改该文件。

## 1. 入口与打包检查

| 类型 | 入口/配置 | 观察结果 |
|---|---|---|
| 源码浏览器版 | `host_ui/run.py::main` → `Config.load` → `create_app` → Uvicorn | 可在 Python 3.12.4 下启动；`--link mock` 覆盖配置链路，mock 在本机内存模拟，不访问机器人。 |
| Windows 桌面版 | `host_ui/unified_desktop.py` → `host_ui/desktop.py` | `desktop.py` 管理 Windows 单实例、LocalAppData 配置、服务与 native WebView2 窗口；依赖 Windows 专用 pywin32/Python.NET/WebView2。 |
| PyInstaller | `host_ui/Lite2HostUI.spec`，入口为 `host_ui/unified_desktop.py` | spec 收集 `host_ui/web`、后端源码及 `navigation_core`；确认静态打包入口，未执行构建，以免覆盖既有产物。 |
| EXE 成品 | 仓库扫描 `*.exe` | 未发现项目交付目录内的 `Lite2HostUI.exe`；扫描到的 EXE 属于 Python 虚拟环境工具。因此本轮没有实际启动/覆盖 EXE，也不能证明已打包 EXE 可运行。 |

**推荐源码快速启动命令（安全 mock）：**

```powershell
cd F:\airace_clean
python host_ui/run.py `
  --config host_ui/config.example.json `
  --link mock `
  --host 127.0.0.1 `
  --port 8711 `
  --no-open
```

`host_ui/config.example.json` 的录制开关为 false；指定它可绕过 LocalAppData 中的持久桌面配置。即便如此，也应在第一次启动前核对配置里的 `record.enabled` 与 `record.dir`。在本机本次验证中，以上命令使用 `lite2_sim/.venv-host-tests/Scripts/python.exe`（Python 3.12.4）原样等价启动，端口改为 `18712`：启动成功，`GET /` 为 200、`map-canvas` 存在，`/api/status` 为 connected mock、`demo_lab` 已加载、pose 有效，`recording.active=false`；随后已停止进程。未运行硬件链路。

## 2. 实际 GUI/mock 验收

用临时目录 `C:\Users\20793\AppData\Local\Temp\airace_m0_gui\config.json` 建立 `record.enabled=false` 的隔离配置，以 `python host_ui/run.py --config <临时配置> --link mock --host 127.0.0.1 --port 18711 --no-open` 启动；之后通过同一服务的 HTTP/WebSocket 接口复现前端工作流。执行结果：

| 检查项 | 实际证据 | 结果 |
|---|---|---|
| GUI 服务启动 | Uvicorn 显示 application startup complete；监听 `127.0.0.1:18711` | 通过 |
| 页面与地图控件 | `GET /` 返回 HTTP 200；HTML 含 `map-canvas` 与 `app.js` | 通过（确认页面被服务，不是原生窗口视觉验收） |
| mock 地图加载 | `GET /api/status` 显示 `link.kind=mock`、`connected=true`、`map.name=demo_lab`、360×240、0.05m/格、模拟 pose | 通过 |
| 操控权限 | WebSocket `/ws` 收到 `hello`，`claim_control` 收到成功 ack | 通过 |
| 目标交互/规划 | 通过 WebSocket 发送等价前端 `{type:"goal",x:1,y:0}`；成功 ack 为“已规划 2 个路径点” | 规划入口通过；未在实体浏览器中鼠标点击画布，故不把它表述为真实鼠标自动化通过 |
| 路径显示数据 | `GET /api/nav/path` 得到 2 个点；状态为 `following`，目标 `[1.0,0.0,null]` | 路径数据/状态通过；canvas 绘制由静态页面和现有前端回归覆盖，未作截图视觉 QA |
| 机器人状态 | `/api/status` 返回 mock 连通、模拟位姿、电量、basic、地图、nav、安全状态 | 通过 |
| 取消 | WebSocket `{type:"nav_cancel"}` 返回成功 ack | 通过 |
| 模拟急停 | WebSocket `{type:"estop",engaged:true}` 返回 ack；随后状态 `safety.estop=true`，链路仍为 mock | 通过；仅内存模拟，没有真实运动 |
| 清理 | 停止 Uvicorn；使用 record 关闭的临时配置重复全部流程 | mock 进程结束；临时输出位置不在仓库/旧基线 |

另外执行 `node host_ui/tests/communication_frontend.cjs`，输出 `Frontend communication regression checks passed`。随后用一次性 Node VM 加载实际 `host_ui/web/map.js`，为 Canvas 提供内存 mock，发送左键 `pointerdown/pointerup`（800×600 画布，像素坐标 424×252），真实 `MapView` 回调得到世界坐标 `(1.00, 2.00)`；`setPath` 后调用真实 `_drawPath`，确认两点路径调用 Canvas `lineTo`。该定向检查通过，未新增测试文件，也不是实体浏览器截图或 GUI 像素级视觉验收。

## 3. 回归测试结果

所有测试均由明确的 host 测试虚拟环境运行；没有运行 `lite2_sim` 的测试套件。

```powershell
& .\lite2_sim\.venv-host-tests\Scripts\python.exe -m pytest `
  host_ui/tests/test_navigation.py `
  host_ui/tests/test_node.py `
  host_ui/tests/test_safety.py `
  host_ui/tests/test_control_worker.py `
  host_ui/tests/test_desktop.py `
  host_ui/tests/test_mock_transport.py -q
```

结果：**123 passed, 1 warning**，11.90 s。警告为 Starlette `TestClient` 使用 `httpx` 的弃用提示；没有失败。

```powershell
node host_ui/tests/communication_frontend.cjs

& .\lite2_sim\.venv-host-tests\Scripts\python.exe -m pytest `
  host_ui/tests/test_map_bundle.py `
  host_ui/tests/test_paths.py `
  host_ui/tests/test_auth.py `
  host_ui/tests/test_sim_ported_nav.py `
  host_ui/tests/test_navigation_shadow.py -q
```

结果：前端通信回归通过；第二组 **33 passed, 1 warning**，1.27 s。警告同上。合计 Python 测试 **156 passed、0 failed**（两个互不重叠的显式测试组）。

## 4. 异常与失败记录

首次试启动时使用了 `host_ui/run.py --link mock ...`，没有传 `--config`。`host_ui/run.py::default_config_path` 优先读取桌面持久配置 `%LOCALAPPDATA%\Lite2HostUI\host_ui\config.json`；该配置将录制设为开启，目录指向旧路径。命令行覆盖了 `ssh_ros` 到 `mock`，但没有关闭自动录制。服务运行约一分钟后，`/api/status` 发现其在 `F:\airace` 创建了以下自动录制目录：

```text
F:\airace\navigation_benchmark\results\p5_nav_deploy\20261116_222717\hardware_sessions\auto_20261119_105326_3f07b7
```

目录中可见 `meta.json`、`events.jsonl`、`navigation.jsonl`、`telemetry.jsonl`（约 1.56 MB）和 `maps/`。服务已停止，随后核对该目录只含本次启动时生成的文件。我尝试删除这一精确目录以恢复旧基线，但系统策略拒绝了该递归删除操作；没有尝试绕过拦截，因此该目录目前仍保留。**“不修改 `F:\airace`”约束在首次启动时已被违反，不能声称旧基线未受影响。**后续复测使用独立临时配置关闭录制。该事故的根因是把 `--link mock` 误当成完整隔离；该参数只换传输链路，不覆盖持久配置中的录制路径/开关。

未发现代码启动异常或回归失败。另一个未完成项是原生 EXE：源码树没有项目 EXE 成品，且本轮按“不覆盖 EXE”边界没有构建，不能提供它的运行日志。

## 5. GUI 对导航运行时的实际依赖

- `host_ui/web/map.js` 将画布坐标转换为世界坐标并调用 `onPick`；`host_ui/web/app.js` 检查操控权限、缓存 `pendingGoal`，用户按前往后通过普通 `/api/goal` 或机载 `/api/tasks` 提交。
- `host_ui/app/server.py::api_goal`、`api_nav_cancel`、`dispatch_client_message` 和 WS endpoint 直接面向 `HostNode`；模块导入 `HostNode`，路由多处将其作为具体类型注解，并直接调用 `set_goal/cancel_nav/snapshot/...`。WS 指令处理还直接调用 `dispatch_client_message(node, message, client_id)`。
- `host_ui/app/node.py::HostNode.__init__` 创建 `PointNavigator`、`SafetyCore`、Explorer、Transport 和 map/frame 状态；`HostNode.set_goal` → `_submit_goal` 调 `self.nav.set_goal`，`HostNode.tick` 调 `self.nav.update`、安全层，再调用 `self.transport.send_velocity`。所以 GUI 服务不是只消费独立导航 API，而是与 Node 实例及控制循环紧耦合。
- `host_ui/app/nav.py::PointNavigator` 拥有路径规划/追踪状态；`plan_path` 中 A*/膨胀/简化由此模块承载，Pure Pursuit 函数从 `navigation_core.pure_pursuit` 导入。配置选项还可直接走 `navigation_core.exploration_grid` / `sim_frontier_port`。`nav.py` 依据文件相对位置向 `sys.path` 插入 `lite2_sim/controllers/sensor_capture`。
- 前端通过状态广播的 `nav.path` 调 `map.js::setPath` 绘制；前端不直接导入 Python 导航类。

## 6. M1：MissionClient 最小 GUI 切入点（本轮不实施）

最小 seam 放在 **服务端 API/WS 到运行节点的边界**，而不是重做页面或将算法搬到浏览器：

1. 新增窄接口 `MissionClient`，只覆盖页面实际需要的 `health/snapshot/submit_goal/cancel/claim-or-heartbeat/estop` 与可选 map/path snapshot；`MockMissionClient` 包装当前 `HostNode`，保持现有执行行为。
2. 在 `host_ui/app/server.py::create_app` 的 `node_factory`/lifespan 单点建立 client（先保留现有 `HostNode` 工厂作为 Mock 实现）；路由与 `dispatch_client_message` 逐步改为调用 client 方法。保留现有 REST/WS JSON 形状，不改变操控权、急停和权限 gate。
3. 增加 `RemoteMissionClient` 适配现有 onboard HTTP/WS 协议；第一步只连可控 fake server。因为 `runtime_node` 与 `onboard.__main__` 当前入口能力不同，M1 开始前需确认远端实际提供 `/api/*`、`/ws`。
4. `host_ui/web/app.js` 仅在切换目标时从现有 `fetchJson`/`wsSend` 迁移到 client facade；地图拾取和绘制的 `host_ui/web/map.js` 保持不动。桌面配置只增加 endpoint/profile 选择，默认仍连现有本地 Host 服务。
5. 新增 host_ui 测试覆盖同一 GUI 协议下 Mock/Remote fake 的目标 ack、path/status、取消、断线只读、急停可达；EXE spec 只在新增模块导致打包收集失败时作最小资源修正。

建议 M1 修改清单：`host_ui/app/server.py`、新增 `host_ui/app/clients.py`（先单文件窄接口，避免无必要包层）、`host_ui/web/app.js`、`host_ui/desktop.py` 的 endpoint 配置（若需要）、`host_ui/tests/test_mission_client.py` 与现有 API/WS 测试。**不改 `host_ui/app/nav.py`、`PointNavigator`、navigation_core 算法、`lite2_sim/` 或任何 EXE 文件。**

## 7. 本轮文件与限制

- 本轮交付：`docs/subsystems/host_ui/M0_GUI_REPORT.md`。
- 未修改任何源码或打包配置；未构建 EXE；未连接 ROS/SSH/UDP；未下发真机运动命令。
- 此报告如实记录首次源码启动导致的旧基线路径写入；请先由项目维护者决定如何处置该录制材料，再继续使用旧基线作为洁净比较对象。




