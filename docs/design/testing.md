# 测试策略

## 层次
1. 运控与共享核心回归：`lite2_sim/tests/`。
2. 上位机离线回归：`host_ui/tests/`。
3. 视觉离线回归：`lite2_sim/tools/verify_rescue_replay.py` 与 `research/rescue_vision/results/onboard_acceptance.xml`（需 conda `yolo_env`）。
4. 官方场地仿真和回归见 [F:/airace_projects/simulation](F:/airace_projects/simulation/README.md)。

## 验收状态分离（不得合并）
- 仿真通过 ≠ 实机通过。
- P6-VISION 第 8 阶段离线通过 ≠ 第 9 阶段真机通过。
- 影子运行（无运动权限）≠ 运动验收。
详见 `docs/audit/代码审计报告_20261118.md` §5 与 `docs/subsystems/onboard/`。
