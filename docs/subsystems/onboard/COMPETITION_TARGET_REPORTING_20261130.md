# 赛事目标上报证据链（2026-11-30）

对应赛事线下挑战规则第 7.3 条：每次确认检测到目标（1–3 个足球代表生命体）时，
从机器人本体保留**同帧 JPEG + 检测框**，写入本轮 `report.jsonl`，在队伍实时窗口
显示；赛后裁判用赛事 U 盘拷贝本轮文件核验。运行期间禁止调用互联网或云端服务，
外发只能走现场局域网。

本文档只描述**代码骨架现状**（本轮实现），不含真机取证：状态见文末"证据分级"。

## 实现范围

| 能力 | 代码位置 |
| --- | --- |
| 同帧绑定（检测框 ⇄ 该帧 JPEG，不混帧） | `navigation_core/rescue.py`：`RescueTargetTracker.evidence_for()` |
| 本轮 `report.jsonl` + `evidence/*.jpg` 落盘 | `lite2_sim/onboard/target_reporting.py`：`RoundEvidenceWriter` |
| 只走局域网的事件上报（开始/检测到生命体/结束） | `lite2_sim/onboard/target_reporting.py`：`LanEventReporter` |
| 接线到机载任务生命周期与检测确认 | `lite2_sim/onboard/runtime.py`：`_begin_competition_round` / `_report_competition_target` / `_finish_competition_round` |
| 配置项（URL/鉴权/字段名全部在此，未定接口不硬编码） | `host_ui/app/config.py`：`competition_report` |
| 队伍实时窗口显示 | 走 `host_ui/app/server.py` 已有的 `node.events.drain()` → WebSocket `{"type":"event"}` 广播，**没有新增前端代码**，事件码为 `competition_round_started` / `competition_target_evidence` / `competition_round_finished` |

默认关闭：`competition_report.enabled=false`（`host_ui/config.json` 与
`host_ui/config.example.json` 同步）。比赛现场要启用，把该键改 `true`，并按下面
"外发上报"一节填 `reporter` 子段。

## 同帧证据怎么算"同帧"

`RescueTargetTracker.update()` 里，一条 track 的 `image_reference` 和
`image_bbox_xyxy`/`image_confidence`/`image_label` 只在**同一个检测项、同一帧**
到达时一起赋值（同一个 `if isinstance(reference, str) and reference:` 分支内）；
后续没有 `image_reference` 的帧不会改动这四个字段。
`evidence_for(target_id)` 一次读出这一组字段，因此不会出现"用第 3 帧的框配第 1 帧
的图"。写不出同帧图（该轮检测从未被视觉侧 `run_rescue_vision.py` 的
`EvidenceCapture` 抓到、或文件已不存在）就在 `report.jsonl` 里记
`evidence_missing=true` 与 `evidence_reason`，**不伪造、不用别的帧顶替**。

`EvidenceCapture` 本身是限流的采样式抓拍（默认 ≤1 张/秒、限量），不保证每条
`TargetConfirmed` 都有对应 JPEG；真要实现"每条确认都有同帧图"，需要后续把视觉侧
抓拍改成"检测到候选球就存帧"（当前未做，见"已知缺口"）。

## 本轮目录结构（U 盘要拷的东西）

```text
<competition_report.round_dir>/<task_id>/
  round.json               # 本轮起止、轮次号、目标计数（round_start 后写一次，round_finish 覆盖为终态）
  report.jsonl             # 每行一个 JSON 对象：一次确认检测的证据记录
  evidence/
    <target_id>-<framestamp_ms>.jpg    # 与 report.jsonl 里 evidence_path 一一对应
  outbox_failures.jsonl    # 外发失败的每一条事件原文（含 payload），仅在失败时出现
```

- `<task_id>` 即机载 `START` 任务的任务号，一轮对应一个（多次 START = 多次上报，
  各自独立目录，不会互相覆盖）。
- `report.jsonl` 每行字段：`schema`、`kind="target_detected"`、`task_id`、
  `round_id`、`round_no`、`target_id`、`timestamp_s`、`label`、`confidence`、
  `bbox_xyxy`、`written_at`；证据部分：`evidence_missing`（true/false）、
  `evidence_path`（相对本轮目录，仅在有同帧图时非空）、`evidence_sha256`、
  `evidence_image_timestamp_s`、`evidence_source_camera`、`evidence_reason`
  （`no_image_reference` / `source_file_not_found` / `copy_failed` / `feature_disabled`）。
- `outbox_failures.jsonl` 每行字段：`schema`、`event`、`payload`、`error`、`failed_at`。

### U 盘拷贝清单（裁判核验用）

1. 拷贝**整个** `<round_dir>/<task_id>/` 目录（含 `evidence/`），不要只拷
   `report.jsonl`——图丢了 `evidence_path` 就成了死引用。
2. 多轮比赛：把本轮用到的每个 `<task_id>/` 目录都拷上。
3. `outbox_failures.jsonl` 若存在，一并拷贝：它证明外发失败时本地证据没丢，
   且哪一条没发出去有据可查。
4. 实时窗口（`host_ui`）里 `competition_target_evidence` 事件是 U 盘拷贝失败时的
   **备用核验**，不能替代文件本身。

### 裁判/人工核对一条记录

```python
import json, hashlib
from pathlib import Path
round_dir = Path("<task_id>")
for line in (round_dir / "report.jsonl").read_text(encoding="utf-8").splitlines():
    row = json.loads(line)
    if row["evidence_missing"]:
        print(row["target_id"], "缺证据:", row["evidence_reason"]); continue
    image = round_dir / row["evidence_path"]
    ok = hashlib.sha256(image.read_bytes()).hexdigest() == row["evidence_sha256"]
    print(row["target_id"], "图存在且校验:", ok, "框:", row["bbox_xyxy"])
```

## 外发上报（局域网）

`competition_report.reporter`：

- `url`：赛事接口地址，留空 = 完全不外发（只落盘）。
- `method`/`headers`：默认 `POST` + 空 header。
- `auth`：`scheme` ∈ `none|bearer|token|basic`；token/username/password
  **优先读 `*_env` 指向的环境变量名**（不把密钥写进 `config.json`），
  字面值仅作本地/测试兜底。
- `events`：内部事件名（`task_started`/`target_detected`/`task_finished`）→
  官方事件名；未定接口留空，原样透传。
- `field_map`：内部字段名 → 官方 payload 字段名；未定接口留空。只有
  `round_id/round_no/target_id/timestamp_s/confidence/label/bbox_xyxy/event/
  task_id/status/reason` 这些白名单键会被转发，`evidence_path`/`sha256` 等本地
  实现细节**不会**发出去。
- `timeout_s`/`retries`/`retry_backoff_s`：失败重试；全部失败后落盘
  `outbox_failures.jsonl`，不影响已写好的本地证据。
- `block_public_destinations`：`true` 时，若 URL 主机是公网 IP 字面量，直接拦截
  不发（记 `report_blocked` 事件 + 转入失败落盘）。**hostname 不做 DNS 校验**
  （不为了"是不是局域网"去查外网 DNS），需操作员人工核对接口文档。

线程模型：`LanEventReporter` 是独立后台线程 + 有界队列，`submit()` 只入队不阻塞，
绝不在控制线程或视觉线程里做同步 HTTP（沿用 `AsyncRecorder` 的模式）。

## 已知缺口（不是本轮范围）

- 视觉侧 `run_rescue_vision.py` 的 `EvidenceCapture` 仍是限流采样，不保证每条
  确认都有同帧 JPEG；要 100% 覆盖需改成"有候选球即存帧"，属后续工作。
- 赛事正式接口文档（《Go2 接口文档》第 9 节、《线下目标上报规范》1.4 A2 证据）
  尚未拿到；`events`/`field_map`/`auth` 目前是空的可替换适配层，拿到官方字段名
  后只改 `config.json`，不改代码。
- 尚未接真机：见下。

## 证据分级

| 项 | 等级 | 说明 |
| --- | --- | --- |
| 同帧绑定、jsonl 逐行 schema、外发失败不丢本地证据 | **OFFLINE-ONLY** | `lite2_sim/tests/test_target_reporting.py` 15 项离线单测 + 全量离线回归通过 |
| 机载接线（开始/确认/结束 → 落盘 + 事件流） | OFFLINE-ONLY | 同上，用 `ShadowRosTransport` 假链路，非真机 |
| 真机每轮确认都有同帧图 | **NEEDS-HW** | 取决于视觉侧抓拍策略与现场磁盘，未上机 |
| 真实赛事接口外发连通性 | **BLOCKED** | 接口文档未定，无法端到端验证 |
| U 盘拷贝核验流程 | UNVERIFIED | 只有文档与脚本示例，无现场取证 |
