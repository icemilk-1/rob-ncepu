# 测试策略

## 层次
1. 包内单元/回归：`ros1_ws/src/lite2_sim/tests/`（26 个测试模块，unittest）。原入口 `tools/run_tests.py`（沙箱安全临时目录）保持不变。
2. 官方专用回归：`scripts/run_tests_official.py` —— 复用同一临时目录逻辑，按 `tests/official_exclusions.json` 跳过依赖自定义场景的测试（官方地图约束下这些场景不随迁）。
3. 官方场地验收：`scripts/run_official_acceptance.py` —— 官方 check/navigate/explore 端到端。
4. 宿主 UI 测试：`ros1_ws/src/host_ui/tests/`（独立）。
5. 视觉离线回归：`lite2_sim/tools/verify_rescue_replay.py` 与 `research/rescue_vision/results/onboard_acceptance.xml`（需 conda `yolo_env`）。

## 官方专用排除
`tests/official_exclusions.json` 列出因自定义场景缺失而跳过的测试 id（module.Class.test）。这些测试的算法逻辑仍有效，只是其真值几何依赖未随迁的 sensor_lab/ruins_reference 配置；完整套件需在旧工作区运行。排除清单由首次全量运行经验确定，透明可回滚。

## 验收状态分离（不得合并）
- 仿真通过 ≠ 实机通过。
- P6-VISION 第 8 阶段离线通过 ≠ 第 9 阶段真机通过。
- 影子运行（无运动权限）≠ 运动验收。
详见 `docs/audit/代码审计报告_20261118.md` §5 与 `docs/p6_onboard/`。
