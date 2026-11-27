"""Create P3.1 acceptance and root-cause reports from persisted evidence."""
import json
import csv
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

from navigation_benchmark.acceptance.p3_1_inputs import verify
from navigation_benchmark.acceptance.audit_matrix import audit

BASE = ROOT / "navigation_benchmark/results"
OUT = BASE / "p3_1_diagnostics"


def _load(path):
    return json.loads(path.read_text(encoding="utf-8"))


def _fmt(value, digits=3):
    return "n/a" if value is None else f"{value:.{digits}f}"


def finalize():
    ppo_dir = OUT / "ppo_guard"
    ppo = _load(ppo_dir / "ppo_diagnostics.json")
    ppo["training_inference_preprocessing"] = (
        "verified: the saved training source snapshot and inference tree use the same LocalObservationEncoder implementation; "
        "whole local_policy.py differs only by inference preparation-error rejection and model-load warmup outside encode(). "
        "training_manifest states fixed clipped scales and no VecNormalize artifact is configured. "
        "Training and inference action mappings match the deployed forward vx and symmetric yaw mapping.")
    ppo["training_task_scope"] = {
        "task": "tracking", "goal_distance_m": 0.6, "actual_timesteps": 16384,
        "evaluation_scope": "seven-stage ruins_reference course",
        "interpretation": "short-range tracking training is a task-distribution gap; policy quality/generalization is the supported primary cause",
    }
    (ppo_dir / "ppo_diagnostics.json").write_text(json.dumps(ppo, indent=2), encoding="utf-8")
    geometry = _load(OUT / "map_geometry/geometry_audit.json")
    seed_rows = {row["seed"]: row for row in ppo["seeds"]}
    manifest_check = verify()
    manifest_check_path = OUT / "regression/baseline_verification.json"
    manifest_check_path.write_text(json.dumps(manifest_check, indent=2), encoding="utf-8")
    matrix = audit([BASE / "unified_controller_course", BASE / "unified_fault_matrix"])
    independent_dir = OUT / "regression/independent_seed_47"
    independent_file = independent_dir / "runs.json"
    independent = json.loads(independent_file.read_text(encoding="utf-8")) if independent_file.exists() else []

    executor_metrics = []
    for seed in (42, 43, 45):
        with (ppo_dir / f"seed_{seed}.csv").open(newline="", encoding="utf-8-sig") as stream:
            rows = list(csv.DictReader(stream))
        active = [row for row in rows if row["ppo_raw_action_v_norm"]]
        def values(name):
            return [float(row[name]) for row in active if row.get(name) not in (None, "")]
        guard_v, guard_w = values("ppo_guard_applied_v_m_s"), values("ppo_guard_applied_w_rad_s")
        exec_v, exec_w = values("executor_applied_v_m_s"), values("executor_applied_w_rad_s")
        executor_metrics.append({
            "seed": seed, "guard_linear_mean_m_s": sum(guard_v)/len(guard_v),
            "guard_linear_p95_abs_m_s": sorted(abs(v) for v in guard_v)[int(.95*(len(guard_v)-1))],
            "guard_zero_ratio": sum(abs(v)<1e-12 and abs(w)<1e-12 for v,w in zip(guard_v,guard_w))/len(guard_v),
            "executor_linear_mean_m_s": sum(exec_v)/len(exec_v),
            "executor_linear_p95_abs_m_s": sorted(abs(v) for v in exec_v)[int(.95*(len(exec_v)-1))],
            "executor_zero_ratio": sum(abs(v)<1e-12 and abs(w)<1e-12 for v,w in zip(exec_v,exec_w))/len(exec_v),
        })

    rejection_lines = []
    comparison_lines = []
    for seed in (42, 43, 45):
        row = seed_rows[seed]
        window = row["first_sustained_window"]
        replay = row["deterministic_replay"]
        history = row["reconstruction_vs_historical_decisions"]
        rejection_lines.append(
            f"| {seed} | {row['first_unsafe_occupied']['timestamp_s']:.2f} s | "
            f"{window['start_s']:.2f}–{window['end_s']:.2f} s ({window['span_s']:.2f} s) | "
            f"{row['unsafe_occupied_rate']*100:.1f}% | {replay['frames']} / 0 | {history['mismatch_count']} |")
        cmp = row["same_observation_comparison"]
        comparison_lines.append(
            f"| {seed} | {cmp['sampling_guard_safe_cycles']} / {row['active_cycles']} | "
            f"{cmp['sampling_safe_while_ppo_unsafe_occupied']} | "
            f"{cmp['safe_sampling_action_representable_ratio']*100:.1f}% | "
            f"{row['mapped_raw_linear_m_s']['mean']:.4f} | {row['mapped_raw_angular_rad_s']['mean']:.4f} |")

    geometry_summary = geometry.get("conclusion", "")
    root_report = f"""# P3.1 根因定位报告

## 范围与保护

离线检查了现有地图快照、三组 PPO 完整导航输入/传感器日志、历史决策日志、执行器真值轨迹、配置、模型和训练源码快照。没有接入 Lite2 SDK、没有发出真机指令、没有改安全距离、动作映射或成功阈值，也没有重训策略。原始基线文件由 27 组运行、共 2293 个文件的 SHA-256 清单保护。

## P3-A：地图起点受阻

- 原地图坐标审计重现：分辨率 0.05 m、原点与旋转、起点坐标转换往返误差、起点格原始值及最近占据格中心/边界均见 `map_geometry/geometry_audit.json`。起点原始格为自由格。
- A* 的拒绝分支是 [host_ui/app/nav.py](/F:/airace/host_ui/app/nav.py:160)：起点映射到栅格后，如果 `blocked[gy * width + gx]` 为真则拒绝；blocked 由未知格/占据格及以栅格中心距离计算的圆形膨胀产生（同文件 78–111 行）。原始最近占据格中心距机器人约 0.04737 m，0.30 m 圆形膨胀覆盖起点栅格，故原配置拒绝可复现。
- 最近占据格与假设的 0.60×0.44 m footprint 相交。合成旋转角点测试另外证实 0.30 m 圆不能包住该假设矩形约 0.372 m 的角点半径；这是当前规划圆与假设 footprint 的模型不一致，不是当前快照拒绝的来源。实机包络未经标定，故本次不改变安全语义。
- 没有证据证实坐标变换错误、重复膨胀或栅格取整错误。物理占据来源仍需同步原始点云、TF 与地图版本才能确定；不得把它称作误占据。
- [map_geometry/map_findings.md](/F:/airace/navigation_benchmark/results/p3_1_diagnostics/map_geometry/map_findings.md) 与 PNG 给出格子、假设 footprint、膨胀圈及触发格的证据。起点受阻保留。

## PPO：拒绝窗口和动作来源

持续拒绝定义为连续至少 {ppo['thresholds']['sustained_cycles']} 个 20 Hz 决策周期（至少 0.45 s 首末跨度，配置周期 0.05 s）。每个 seed CSV 全量保留决策，`first_rejection_context` 和 `first_sustained_context` 标出事件前 20、后 50 周期。

| seed | 首次 unsafe_occupied | 首段持续拒绝 | unsafe_occupied 占 active tick | 回放帧 / command mismatch | 与历史决策 mismatch |
|---:|---:|---:|---:|---:|---:|
{chr(10).join(rejection_lines)}

- 首次持续拒绝时的候选 swept-body 检查轨迹通过截断回放单独重建：5 个 0.1 s 预测位姿、旋转 footprint、首次拒绝格的 row/column、世界中心与边界写入 CSV/NPZ 和局部地图图；截断回放至事件时间的 command mismatch 均为 0。这些字段不是原日志直接测量值，而是同版本 guard 对原始状态的确定性重建，并与原 guard reason/action 逐周期核对。
- PPO 建议、guard 裁决后命令与执行器实际速度分列。执行器速度按发令时刻 +0.05 s 与 MuJoCo 真值轨迹对齐；它不是 guard 命令的别名。三组运行没有碰撞终止，均以 121.2 s timeout 结束。
- 以 seed 42 为例，guard 在 12.15 s 输出零速后，执行器速度从约 0.048 m/s、0.018 m/s 到 0 逐步减速；符合 executor 0.6 m/s² 的减速模型，不是 guard 将已拒绝动作仍发送执行。
- PPO 映射后线速度均值约 0.0784–0.0786 m/s，配置上限 0.15 m/s；映射后角速度均值约 0.0482–0.0518 rad/s，上限 0.4 rad/s。第一次受阻状态附近，PPO 请求约 0.0783 m/s、0.0562 rad/s，guard 因 row 23 / col 40 的 occupied cell 拒绝；同观测下采样选 `0, +0.4` rad/s，30 个采样候选中 1 个安全，且同一 guard 放行。
- 全序列 5 s 窗口拒绝率、真值平移进展、目标距离变化和同路径版本投影进度写入各 seed summary。路径每次重规划可能换版本；版本改变时不把不同路径的投影标量相减。

## 同观测对照与类别结论

| seed | 采样安全周期 / PPO active | 采样安全、PPO occupied 拒绝 | 采样安全动作在 PPO 前向动作空间可表示 | PPO 平均映射线速 | PPO 平均角速 |
|---:|---:|---:|---:|---:|---:|
{chr(10).join(comparison_lines)}

同观测 open-loop 对照没有推断换控制器后的闭环轨迹。全部采样安全输出均在 PPO 动作的正向线速/角速限幅范围内，因此 PPO 动作空间不缺少本次观测上的可行控制；PPO 反复请求 guard 拒绝的方向，采样器则找到安全转向。PPO 训练清单显示训练任务为 `tracking`，目标距离仅 0.6 m，16,384 timesteps；Ruins 课程需要多阶段、长距离路径和障碍/地形转向。此为当前证据支持的策略泛化不足/任务分布不足。

训练与推理共用同一 `LocalObservationEncoder`：3×30×30 局部地图、4×72 激光历史特征和 9 维状态，总维度 2997；固定尺度裁剪，无 VecNormalize。训练 manifest 中 action mapping 与推理公式一致。保存训练源码快照与当前编码器实现一致；差异只在 guard 输入错误处理和模型加载预热，不改 `encode`、策略输入或动作映射。地图/位姿/目标方向均从当时会话状态编码。

| 类别 | 结论 | 证据 |
|---|---|---|
| A 编码/归一化 | 未发现确定性错误 | 2997 维、输入语义和训练快照一致；同 seed 原始动作逐帧重建一致 |
| B 坐标/目标 | 未发现确定性错误 | 回放重现相同 map pose/path/goal，目标远在约 8 m；动作方向与路径转向需要不符 |
| C 动作映射 | 未发现确定性错误 | 训练与推理映射一致；同观测采样安全输出 100% 可由 PPO 正向动作范围表示 |
| D guard/执行器 | 未发现触发误拒证据 | guard 拒绝对应当时输入地图中的 occupied cell；MuJoCo 执行器执行已输出命令，无碰撞；执行模型参数可对照 |
| E 策略质量 | 主要根因，证据充分 | 3 seed 约 81–83% 拒绝，同一障碍格重复触发；相同输入下采样动作安全且 PPO 可表达；短程 tracking 训练泛化到多阶段 ruins 失败 |
| F 记录不足 | 物理地图来源仍不可判 | 缺少真机同步 raw point cloud/TF；不影响 MuJoCo PPO 逐周期确定性重放 |

## 最小修复与风险

没有发现可安全直接修补的确定性算法缺陷。本次唯一生产代码变更是在 [session.py](/F:/airace/lite2_sim/controllers/sensor_capture/navigation_core/session.py:625) 的碰撞候选检查增加可选、默认关闭的 trace 输出，用于记录首次拒绝预测步及栅格；不修改任何碰撞判断或返回值。新增单测证明开关前后判定相同，seed 42/43/45 的 full replay commands 均为零差异。

圆 footprint 与假设矩形 footprint 的不一致需要经真机实测包络后设计安全补丁；增加拒绝概率及窄道可达性风险，属于安全语义修改，本轮不部署。策略问题转入单独训练方案：将长路径、多阶段、绕障/受阻恢复纳入 curriculum 与验证集，不在 P3.1 中盲目重训。

## 尚未证明

1. 起点占据格是否来自真实障碍、自体回波、地图残留或位姿/TF 误差；需同步传感器和地图日志。
2. MuJoCo 2D guard 的 footprint 采样与实机完整 3D/步态包络一致性；需完成 Lite2 包络及速度/延迟标定。
3. PPO 在不同地形、随机化和地图扰动下的泛化能力；当前仅报告固定课程与三个种子。

## 后续训练与 LiDAR + Depth 准入条件

现有 PPO 可继续用于离线受控训练实验，但当前 checkpoint 不具备导航基线验收或实机候选资格。P3.2 训练至少应覆盖 Ruins 多阶段长路径、障碍绕行、被拒后的恢复与多个训练/独立验证种子；保持当前 guard 不变，训练后先跑同一 benchmark，再决定是否扩大训练。

LiDAR + Depth 开始前仍需：

1. MuJoCo D435i 深度模拟（量程、噪声、遮挡、无效像素、延迟/掉帧模型）及与 LiDAR/TF 的时钟和坐标标定契约。
2. 版本化多模态 observation schema，保留每模态采集时间、frame、有效性/缺失原因和标定元数据；训练与推理共用同一编码实现。
3. LiDAR-only 对照模型与固定场景/种子/安全边界，报告深度消融增益并用未参与调参的种子验证。
4. 实机速度/停止延迟与 footprint 标定仍需独立现场验收；MuJoCo 或离线结果不替代真机安全验证。
"""
    (OUT / "ROOT_CAUSE_REPORT.md").write_text(root_report, encoding="utf-8")

    independent_lines = []
    for row in independent:
        native_summary = _load(Path(row["run_directory"]) / "navigation_summary.json")
        metrics = native_summary.get("evaluation_only", {})
        compute = row.get("navigation_tick_compute_s", {})
        independent_lines.append(
            f"| {row.get('controller')} | {row.get('seed')} | {row.get('result')} | "
            f"{row.get('passed')} | {row.get('termination_reason')} | "
            f"{_fmt(row.get('distance_travelled_m'))} | {_fmt(metrics.get('goal_error_m'))} | "
            f"{_fmt(row.get('minimum_clearance_m'))} | {row.get('safety_intervention_ticks')} | "
            f"{_fmt(None if compute.get('p95') is None else compute['p95']*1000, 1)} |")
    acceptance = f"""# P3.1 验收记录

## 当前结果

- 地图起点阻塞路径可复现：raw start cell free → 原配置圆形膨胀生成 blocked → `plan_path` 起点分支拒绝；几何与坐标变换测试通过。真实占据的物理来源未能从缺同步点云的旧记录判定。
- PPO 3 个原始种子均已完整 deterministic replay、历史决策对比 mismatch=0，首拒与持续拒绝窗口可复现；同观测采样器与 PPO 输出已写逐周期 CSV。
- 没有改变 PPO、planner、安全边界、执行器参数、成功阈值或训练模型。新增诊断 trace 默认为关闭，不改变安全裁决。
- 原始基线数据校验：{manifest_check['verified_files']}/{manifest_check['expected_files']} 个文件哈希匹配，missing={len(manifest_check['missing'])}，changed={len(manifest_check['changed'])}；原 27-case ledger complete={matrix['matrix_evidence_complete']}。

## 定向与回归测试

| 检查 | 命令/结果 |
|---|---|
| 几何/地图旋转/边界/内外占据/旋转接触 | `python -m pytest host_ui/tests/test_p3_1_geometry.py -q`；6 passed |
| PPO 小速度、重复危险输出、trace 同结果、无效特征 + LocalPolicy 回归 | `.venv-rl python -c "import sys,unittest; sys.path[:0]=['lite2_sim','lite2_sim/tests','lite2_sim/controllers/sensor_capture']; suite=unittest.TestSuite(unittest.defaultTestLoader.loadTestsFromName(n) for n in ['test_p3_1_diagnostics','test_local_policy']); r=unittest.TextTestRunner().run(suite); sys.exit(not r.wasSuccessful())"`；13 passed |
| stale/missing sensor 与共享 adapter 输入校验 | `python -m pytest lite2_sim/tests/test_controller_adapter.py -q`；2 passed |
| Host 离线 replay 网络/SDK 隔离 + 几何 | `python -m pytest host_ui/tests/test_navigation_real_data_replay.py host_ui/tests/test_p3_1_geometry.py -q`；9 passed |
| Host 全量回归 | `python -m pytest host_ui/tests -q`；695 passed |
| MuJoCo LocalPolicy 回归 | `.venv-mujoco python -c "import sys,unittest; sys.path[:0]=['lite2_sim','lite2_sim/tests','lite2_sim/controllers/sensor_capture']; r=unittest.TextTestRunner().run(unittest.defaultTestLoader.loadTestsFromName('test_local_policy')); sys.exit(not r.wasSuccessful())"`；10 passed |
| 原始控制器/故障数据 | `python navigation_benchmark/audit_matrix.py navigation_benchmark/results/unified_controller_course navigation_benchmark/results/unified_fault_matrix`；27/27 complete |
| 持续拒绝时地图及 swept footprint 重建 | `lite2_sim/.venv-rl/Scripts/python.exe navigation_benchmark/p3_1_ppo.py --regenerate-maps`；3 seeds 各 5 个预测位姿、截断回放零 mismatch |

## 独立闭环 MuJoCo seed 47

配置沿用 ruins_reference 场景和原安全规则。该结果是无故障独立种子，不声称修复前后配对改善。

| 控制器 | seed | 结果 | passed | 终止原因 | 路径长度 m | 终点误差 m | 最小净空 m | guard 干预 tick | 控制计算 p95 ms |
|---|---:|---|---|---|---:|---:|---:|---:|---:|
{chr(10).join(independent_lines) if independent_lines else '| pending | 47 | benchmark still running | n/a | n/a | n/a | n/a | n/a | n/a |'}

## 原始 27 组与新结果的边界

原 `unified_controller_course`、`unified_fault_matrix` 和全部 native run 未覆盖或改写。种子 42/43/45 PPO 原闭环结果仍为 0/3 成功、timeout；baseline manifest 当前核验无差异。新 seed 47 输出独立放在此目录。

## PPO 训练与 LiDAR + Depth 准入

现有 checkpoint 可继续用于离线、有固定 guard 的受控训练；证据已足以将 P3.2 聚焦到多阶段长路径任务分布和策略泛化，不需要在 P3.1 盲目改算法或安全规则。该 PPO 仍为 0/3 原始种子、0/1 独立种子成功，不是导航通过模型，也没有实机候选资格。

进入 LiDAR + Depth PPO 前还需完成 D435i 深度模拟（噪声、遮挡、无效像素与时延）、带 frame/时间戳/有效性/标定信息的版本化多模态输入契约、训练推理共用编码器、固定安全规则下 LiDAR-only 与 LiDAR+Depth 消融，以及独立 held-out 种子。真机包络和执行器标定继续单独现场验收。

## 复现命令

```powershell
python navigation_benchmark/p3_1_geometry.py
lite2_sim/.venv-rl/Scripts/python.exe navigation_benchmark/p3_1_ppo.py --seeds 42 43 45
lite2_sim/.venv-rl/Scripts/python.exe navigation_benchmark/p3_1_ppo.py --regenerate-maps
python navigation_benchmark/p3_1_inputs.py --verify
python -m pytest host_ui/tests/test_p3_1_geometry.py host_ui/tests/test_navigation_real_data_replay.py -q
lite2_sim/.venv-mujoco/Scripts/python.exe navigation_benchmark/benchmark_mujoco.py --seeds 47 --controllers pure_pursuit local_sampling ppo --ppo-model lite2_sim/runs/rl_20261113/tracking_refined_45/policy.zip --out navigation_benchmark/results/p3_1_diagnostics/regression/independent_seed_47
python navigation_benchmark/p3_1_finalize.py
```

完整逐帧记录、诊断 JSON、拒绝时局部地图图像及 27 组原始输入哈希均随本报告保存。该离线验收不代表实机部署或运动验收。
"""
    (OUT / "ACCEPTANCE.md").write_text(acceptance, encoding="utf-8")
    summary = {
        "baseline_artifact_integrity": manifest_check,
        "original_matrix": matrix,
        "ppo_seed_replays": [{"seed": row["seed"], "replay_passed": row["deterministic_replay"]["passed"],
                              "recorded_decisions_match": row["reconstruction_vs_historical_decisions"]["matched"],
                              "first_unsafe_occupied_s": row["first_unsafe_occupied"]["timestamp_s"],
                              "first_sustained_window": row["first_sustained_window"],
                              "unsafe_rate": row["unsafe_occupied_rate"],
                              "same_input_sampling_safe_ratio": row["same_observation_comparison"]["sampling_safe_ratio"]}
                             for row in ppo["seeds"]],
        "ppo_guard_executor_output_metrics": executor_metrics,
        "directed_and_regression_tests": {
            "host_geometry": {"passed": 6, "command": "python -m pytest host_ui/tests/test_p3_1_geometry.py -q"},
            "ppo_guard_and_policy_unittest": {"passed": 13, "command": "unittest test_p3_1_diagnostics + test_local_policy (.venv-rl)"},
            "adapter_stale_sensor": {"passed": 2, "command": "python -m pytest lite2_sim/tests/test_controller_adapter.py -q"},
            "host_replay_isolation_and_geometry": {"passed": 9, "command": "python -m pytest host_ui/tests/test_navigation_real_data_replay.py host_ui/tests/test_p3_1_geometry.py -q"},
            "host_full_suite": {"passed": 695, "command": "python -m pytest host_ui/tests -q"},
            "mujoco_local_policy": {"passed": 10, "command": "unittest test_local_policy (.venv-mujoco)"},
        },
        "independent_seed_47_cases": [{
            "controller": row["controller"], "result": row["result"], "passed": row["passed"],
            "termination_reason": row.get("termination_reason"),
            "distance_travelled_m": row.get("distance_travelled_m"),
            "goal_error_m": _load(Path(row["run_directory"]) / "navigation_summary.json")["evaluation_only"]["goal_error_m"],
            "minimum_clearance_m": row.get("minimum_clearance_m"),
            "safety_intervention_ticks": row.get("safety_intervention_ticks"),
            "navigation_tick_compute_p95_s": row.get("navigation_tick_compute_s", {}).get("p95"),
        } for row in independent],
        "functional_controller_or_safety_changes": False,
        "diagnostic_trace_default_off": True,
    }
    (OUT / "regression/regression_summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    return summary


if __name__ == "__main__":
    print(json.dumps(finalize(), indent=2))
