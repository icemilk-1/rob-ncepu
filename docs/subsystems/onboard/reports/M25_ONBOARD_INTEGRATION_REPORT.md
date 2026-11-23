# M2.5 onboard Runtime 跨端 Shadow 集成报告

日期：2026-11-19  
范围：仅在 `F:\airace_clean` 中检查、修改和保存交付物。所有导航输入均为确定性 IPC 回放；没有连接 ROS Master、机器人 SDK 或 `/airace/cmd_vel`，没有发送真实运动指令。

## 结论

现有 HTTP/WS API 生命周期和旧 `runtime_node` 曾各自创建 `OnboardNode` 与 tick loop，存在双 Runtime/双导航实例风险。现在 `lite2_sim.onboard.__main__` 是唯一入口，借助现有 `host_ui.app.server.create_app` 生命周期创建一个节点并运行固定 25 Hz tick；`runtime_node` 只委托到该入口。`OnboardNode.tick` 每 200 ms 发布导航状态和路径诊断，保留 ROS ingress 消费的诊断数据。

WSL Ubuntu 22.04 x86_64 的 Shadow 服务、Windows HTTP/WS 联测、故障回放、互斥和打包提取验证均已完成。当前证据支持 Shadow 联调，不构成 Xavier/aarch64、真实 ROS Melodic、硬件导航或实机安全验收。

## 唯一实例与 API 行为

- `python -m lite2_sim.onboard` 持有 MissionLedger 对应的 `flock`；对同一 ledger 的第二个进程以 `Another onboard runtime owns this mission ledger` 退出。实测是在第一个服务运行期间启动第二个服务，第二实例未启动。
- HTTP 与 WS 继续使用 Host UI 的既有 FastAPI 路由、消息和业务错误语义。服务绑定 `127.0.0.1`，WSL runner 将配置、ledger、锁和 Unix IPC socket 放在 `/tmp/airace-onboard-shadow.*`（ext4）临时目录；退出时清理。已核对端口 8720 无监听，临时目录无残留。
- `/api/health` 报告 `runtime.location=onboard`、`motion_output_enabled=false`。候选速度只作为 Shadow 建议；authority 为 `shadow_no_sdk`。
- Windows 联测涵盖：身份匹配/不匹配、缺失操控权、过期控制 session、两客户端同命令幂等、同 ID 不同内容冲突、地图路径坐标系、WS hello/cancel ACK、断线后任务暂停、重连不自动重投及人工幂等重试。

## 验证结果

| 验证 | 结果 | 证据 |
|---|---:|---|
| WSL Runtime/ROS ingress/Shadow 配置/单实例测试 | 73 passed | `lite2_sim/tests/test_onboard_runtime.py`、`test_onboard_ros_ingress.py`、`test_onboard_transport_regressions.py`、`test_onboard_shadow_config.py`、`test_onboard_single_owner.py` |
| Windows 对应测试 | 66 passed, 7 skipped | Windows Python；跳过项为平台条件项 |
| Host 导航/节点/安全/ROS adapter/终端回归 | 122 passed, 1 skipped | `host_ui/tests/test_navigation.py`、`test_node.py`、`test_safety.py`、`test_ros_adapter.py`、`test_onboard_terminal.py` |
| WSL compileall | passed | onboard、ingress、回放及联测脚本 |
| IPC 故障回放 | 恢复/失效状态符合注入 | localization invalid、输入停止导致 stale、socket 断开重连日志 |
| 不可达 GOTO | 拒绝，空路径，Shadow candidate 归零 | [`m25_unreachable.json`](../../../acceptance/m25_unreachable.json) |
| Windows → WSL 实际 HTTP/WS | passed | [`m25_windows_cross_end_final.json`](../../../acceptance/m25_windows_cross_end_final.json) |
| 打包候选提取验证 | compile/import passed；Windows health HTTP 200 | [`m25_extracted_bundle_health.json`](../../../acceptance/m25_extracted_bundle_health.json) |

Windows pytest 在通过摘要后报告过清理 `pytest-current` 临时链接的 atexit `PermissionError`；测试进程返回码为 0，失败不在测试断言或应用代码中。WSL pytest 与 Host 回归正常结束。

Windows 联测报告中，两客户端以同一 `command_id` 提交得到同一 task，其中一个返回 `duplicate=true`；相同 ID 更换命令内容返回 conflict。WS cancel ACK 的范围明确为 `shadow_candidate_only`，`sdk_stop_confirmed=false`。断线任务保持 paused，重连不会自动重投。

IPC 日志 `m25_ipc_replay_final.jsonl`（归档至 `F:/airace_archive/20261121/repository_artifacts/docs/acceptance/`） 是持续健康输入回放；另有 invalid localization、stopped input 和 socket reconnect 故障日志。[`m25_ipc_task_ingress.jsonl`](../../../acceptance/m25_ipc_task_ingress.jsonl) 向 IPC 注入 GOTO 后，因回放不移动机器人/模拟位姿而最终转为 stuck，这是无运动 Shadow 情境下的预期观察，不是实机规划验收。

## 候选包

- ZIP：`dist/onboard-shadow-m25-20261119/lite2_onboard_shadow_m25.zip`
- SHA-256：`2762f15b5a333044bbb5a469fc6a1f5dac66a1d8ea775e36ac534e5c208f9b47`
- 清单：包内 `MANIFEST.json` 和 `SHA256SUMS`；78 个源文件，11 个选定导航核心文件通过 Python 3.6 AST 语法检查。
- Windows 解压目录已归档至 `F:/airace_archive/20261121/repository_artifacts/docs/acceptance/evidence/m25_extracted_bundle_20261119/`。解压副本在 WSL 编译、导入后实际启动，Windows 访问 `/api/health` 成功；其身份为 `d2292e6ff27ae21c82172ab4b22fad85`，并报告运动输出关闭。服务已停止，WSL 临时状态已清理。
- Runtime/API 要求 Python 3.10+。ROS Melodic ingress 仍为单独 ROS/Python 进程。现有 systemd unit 带有 `/home/ysc/airace_p6_onboard/source` 站点路径，只能作为模板，部署前必须按现场路径审核修改。

## 现场只读检查与回滚

1. 先确认现场软件负责人、当前 Runtime PID、启动方式、配置与 ledger 路径；只读检查 systemd 状态、进程、端口、文件系统类型、Python 版本、包哈希和导航状态。不要启动服务、抢占 ledger 或连接运动输出。
2. 确认目标 ledger 当前没有 owner，归档现有配置/ledger/日志和 SHA-256；对照部署包 `MANIFEST.json`，确认 Shadow 配置显式为 onboard + shadow、运动输出关闭，绑定地址仅为预期网卡/回环地址。
3. 在独立维护窗口部署前，逐项审核 systemd 路径、用户/权限、Python ABI、ROS Melodic ingress 与 IPC socket 权限；现场仍需单独验证 aarch64 依赖和无 SDK 输出。完成 dry-run/健康检查并获得现场负责人许可后，才可讨论启动。
4. 回滚时先由现场负责人停止本次服务；保留本次日志和 ledger 快照，再恢复已归档的 unit、配置和包版本。核对旧版本 hash、唯一 ledger owner、预期端口和健康状态；若状态不清楚就保持停机并交由现场负责人处理。

本报告不授权实机运行，也不表示现场审批已完成。
