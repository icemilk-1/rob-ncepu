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

`EvidenceCapture` 现在按"该帧有球类检测项（label ∈
`ball/soccer_ball/football/sports_ball`）就存图"抓拍，不再限流采样；每条
`TargetConfirmed` 原则上都对应一次同帧存图。磁盘占用靠容量上限保护：视觉侧
`~evidence_dir` 目录按文件名里的序号轮转（FIFO），保留最近 `~evidence_limit`
张（默认 300），超限先删最旧一张，不会因为写满而拒绝新帧。
`evidence_for()` 取的是该 track 最近一次成对写入的 `image_reference`（每帧新
检测都会覆盖成更新的图，见 `rescue.py` 的同一 `if` 分支），所以拷贝时引用的
永远是最新写入、离淘汰点（最旧的一张）最远的一端；正常帧率下不会被轮转误删，
只有当视觉发布到机载拷贝之间的延迟远超"写满 `~evidence_limit` 张"的时间才可能
撞上这个窗口，真机上需按现场帧率核对（见"证据分级"）。
`event["image_reference"]` 本身只是路径字符串（不含图片字节），进
`/rescue/detections`（`std_msgs/String` JSON）的报文体积不受此改动影响。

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

- 视觉侧抓拍策略已改成"有候选球即存帧 + FIFO 轮转封顶"（见上文），但真机上
  连续检测的帧率、现场磁盘余量、以及轮转窗口与机载拷贝延迟的关系，都还没在
  Xavier 上跑过，不能只凭离线用例断定"每条确认一定有同帧图"。
- 赛事正式接口文档（《Go2 接口文档》第 9 节、《线下目标上报规范》1.4 A2 证据）
  尚未拿到；`events`/`field_map`/`auth` 目前是空的可替换适配层，拿到官方字段名
  后只改 `config.json`，不改代码。
- 尚未接真机：见下。

## 证据分级

| 项 | 等级 | 说明 |
| --- | --- | --- |
| 同帧绑定、jsonl 逐行 schema、外发失败不丢本地证据 | **OFFLINE-ONLY** | `lite2_sim/tests/test_target_reporting.py` 15 项离线单测 + 全量离线回归通过 |
| 机载接线（开始/确认/结束 → 落盘 + 事件流） | OFFLINE-ONLY | 同上，用 `ShadowRosTransport` 假链路，非真机 |
| 抓拍策略（有球即存、非球帧跳过、超上限轮转、重启后收敛到上限内） | **OFFLINE-ONLY** | `lite2_sim/tests/test_rescue_mission.py` 4 项新用例，用假 `cv2` 走真实 `EvidenceCapture` 逻辑；`.venv-host-tests` 无 opencv，真实 JPEG 编码那一项仍跳过，仅在装有 cv2 的环境（如真机）才会执行 |
| 真机每轮确认都有同帧图 | **NEEDS-HW** | 取决于现场帧率、磁盘余量、轮转窗口与拷贝延迟，未上机 |
| 真实赛事接口外发连通性 | **BLOCKED** | 接口文档未定，无法端到端验证 |
| U 盘拷贝核验流程 | UNVERIFIED | 只有文档与脚本示例，无现场取证 |
