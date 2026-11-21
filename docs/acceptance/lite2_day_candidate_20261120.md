# Lite2 白天候选包验收记录（2026-11-20）

## 已执行

- `python -m py_compile`：`ssh_ros_stream.py`、`lite2_live.py`、`bridge_runtime.py` 通过。
- 目标回归：`host_ui/tests` 与机载执行/运行时相关测试，结果 **816 passed, 4 failed**。
- 失败项均为当前工作区既有测试环境/资产问题：WebSocket 首帧时序、缺失历史 session telemetry、以及旧测试对 `create_app` 参数签名的假设；不属于本轮协议、限速、断链或桥运行时测试。
- 针对本轮改动的定向回归：**183 passed**（协议、UDP、SSH stream、桥运行时、会话、执行门禁、机载运行时）。
- 从候选包解包目录直接运行 GUI/协议/UDP/桥/SSH 回归：**133 passed**。该彩排补入了 GUI 导航依赖 `lite2_sim/controllers/sensor_capture/navigation_core`；此前仅复制硬件目录会导致解包后导入失败，现已修复。

## 候选包

- 文件：`dist/lite2-day-candidate-20261120.zip`
- SHA-256：`A379882E9E09E2EEFD63DFA2C3B6FA0AB082B4C5267FC30F0C38B313188BCF24`
- 包内 `MANIFEST.sha256`：209 个文件条目。
- 包内新增 `现场调试记录模板.md`，用于逐项记录点动、断开和 GOTO 证据。
- 一键彩排：`python lite2_day_candidate_acceptance.py .` 输出 `ok=true`，覆盖限速 profile、三态停车诊断和清单校验。
- 当前 profile：前进 `1.0 m/s`、后退 `0.5 m/s`、偏航 `0.5 rad/s`。

## 仍需现场确认

候选包不能证明真实底盘平移或停稳；晚上必须按现场操作单记录控制器收到的目标速度、实际平移和停车后残余位移。GOTO 只有在低速点动通过后执行。

本轮只读网络检查中 `192.168.1.103` 与 `192.168.1.120` 均未回应 ICMP（单次 500 ms 超时），因此没有发送任何运动命令；现场链路恢复后再执行真机验收。

桥端执行诊断现在明确输出 `status=zero_sent`、`vendor_zero_confirmed` 或 `feedback_insufficient`，并保留对应时间戳。
