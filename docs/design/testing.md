# 测试策略

## 层次
1. 运控与共享核心回归：`lite2_sim/tests/`。
2. 上位机离线回归：`host_ui/tests/`。
3. 视觉离线回归：`lite2_sim/tools/verify_rescue_replay.py` 与 `research/rescue_vision/results/onboard_acceptance.xml`（需 conda `yolo_env`）。
4. 官方场地仿真和回归见 [F:/airace_projects/simulation](F:/airace_projects/simulation/README.md)。

## 驱动路径（测试口径）
测试必须在**驱动路径**上制造触发条件：通过公开入口 + `tick` 推进让内部状态自然成立。
禁止在断言前直接伪造被测组件的内部状态（私有时间戳、计数器、标志），或手工调用被测机制自身
（如 `connect()`、`take_*()`）来“代替生产代码完成那一步”；这类用例只证明“机制存在”，不证明
“机制会运行”。例外：被测对象本身就是该状态机、且用例名/注释明确说明时，可以直接构造内部状态。

时间相关机制（心跳、超时、看门狗、静默判定）应支持**注入时钟**（默认 `time.monotonic`）。
测试用假时钟驱动机制：既走真实判定路径，又不依赖墙钟或 `sleep`；禁止直接写机制内部的
时间戳来“制造”触发条件。

## 验收状态分离（不得合并）
- 仿真通过 ≠ 实机通过。
- P6-VISION 第 8 阶段离线通过 ≠ 第 9 阶段真机通过。
- 影子运行（无运动权限）≠ 运动验收。
详见 `docs/audit/验收状态矩阵_20261118.md` 与 `docs/subsystems/onboard/`。
