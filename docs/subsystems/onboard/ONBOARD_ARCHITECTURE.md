# P6-ONBOARD architecture

2026-11-17。当前部署为机载 execute 服务（2026-11-21 起）：手动遥控已真机 VERIFIED，自主 GOTO 运动仍待 S0 现场验收

Xavier 上 Python3.10 进程直接复用 HostNode、PointNavigator、SafetyCore 及 navigation_core。ROS Melodic Python2 ingress 在同机通过 Unix socket 输送地图、状态、原始时间戳 TF 匹配结果。前沿与 A* 继续调用已有实现。MuJoCo 和 Replay 继续使用同一 navigation_core 源文件。

原 UI 的机载终端通过 SSH 端口转发访问机载 8720，仅承载页面、任务和状态。START、GOTO、PAUSE、RESUME、CANCEL 使用持久 command_id/task_id。RETURN 和 ABORT 当前报告能力未验收。

源码位于 lite2_sim/onboard。机载路径 /home/ysc/airace_p6_onboard。日志使用有界后台队列，溢出计数可见，任务授权账本独立持久化。最新 AsyncRecorder 接线已通过相关定向回归，已同步至机载并接收本地数据。原生终端smoke通过，使用当前Anaconda解释器运行。

完整软件迁移、SCAN安全候选、现场运动与完整任务均需继续验收。
