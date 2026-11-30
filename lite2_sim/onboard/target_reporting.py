"""离线可测的赛事"目标上报"证据链：同帧落盘 + 只走局域网的外发上报。

设计约束（对应工程约定，改前必读）：

* 本模块只做**记录与上报**，不碰运动、桥、安全链路；所有函数都是纯数据/文件
* I/O 或后台线程里的 HTTP 发送，调用方（``lite2_sim/onboard/runtime.py``）在
  检测确认、任务开始/结束时调用。
* 帧是否可用不是这里决定的：调用方先经
  ``navigation_core.rescue.RescueTargetTracker.evidence_for()`` 取"同帧"证据对
  （参考路径 + 该帧上的检测框/置信率/类别），本模块只负责把这一对**原样落盘**，
  写不出图就记 ``evidence_missing``，绝不伪造或换帧顶替。
* 外发上报是尽力而为：本地证据（``report.jsonl`` + 图片）先写、必写；HTTP
  发送在独立线程里做，失败重试若干次后落盘到 ``outbox_failures.jsonl``，不影响、
  也不回滚已经写好的本地证据。
* 赛事正式接口字段未定，所以 URL、鉴权字段名、事件名、payload 字段名全部从
  ``config.competition_report`` 读取，代码里不硬编码任何猜测的官方字段名；
  ``field_map``/``event_names`` 缺省即原样透传内部语义键名。
* 只走局域网：配置的目标主机如果是 IP 字面量，必须是私网/回环/链路本地地址才
  发送，否则记一条本地事件并转入失败落盘，不发往公网；hostname 不做 DNS 校验
  （避免为了"是不是局域网"去查外网 DNS），只做一次提示，由操作员人工核对接口文档。
"""
from __future__ import annotations

import hashlib
import ipaddress
import json
import shutil
import threading
import time
import urllib.error
import urllib.request
from collections import deque
from pathlib import Path
from typing import Any

#: 三个内部语义事件名（不是官方字段名，官方映射见 config.competition_report.events）。
EVENT_TASK_STARTED = "task_started"
EVENT_TARGET_DETECTED = "target_detected"
EVENT_TASK_FINISHED = "task_finished"
REPORT_EVENTS = (EVENT_TASK_STARTED, EVENT_TARGET_DETECTED, EVENT_TASK_FINISHED)

EVIDENCE_SCHEMA = "lite2-target-evidence-v1"
ROUND_SCHEMA = "lite2-competition-round-v1"
OUTBOX_SCHEMA = "lite2-report-outbox-failure-v1"
#: 外发失败落盘的文件名，写在 ``on_failure_path`` 指向的本轮目录里。
OUTBOX_FAILURES_FILENAME = "outbox_failures.jsonl"

#: 只有这几个键会被 field_map 改名转发给赛事接口，其余内部键（sha256、reason 等）
#: 不外发，避免把本地实现细节塞进一个还没定下来的官方 payload。
FORWARDABLE_FIELDS = ("round_id", "round_no", "target_id", "timestamp_s", "confidence",
                      "label", "bbox_xyxy", "event", "task_id", "status", "reason")


def _json_line(path: Path, row: dict) -> None:
    """追加一行 JSON（``report.jsonl`` 每行一个对象，供裁判直接逐行读取）。"""
    path.parent.mkdir(parents=True, exist_ok=True)
    text = json.dumps(row, ensure_ascii=False, separators=(",", ":"), default=str) + "\n"
    with path.open("a", encoding="utf-8") as handle:
        handle.write(text)
        handle.flush()


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(65536), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _is_public_destination(host: str) -> bool:
    """True 仅当 host 是明确的公网 IP 字面量；hostname 一律返回 False（不解析 DNS）。"""
    if not host:
        return False
    try:
        address = ipaddress.ip_address(host)
    except ValueError:
        return False
    return not (address.is_private or address.is_loopback or address.is_link_local)


class RoundEvidenceWriter:
    """一轮（一次 START 任务）一个目录：report.jsonl + evidence/*.jpg。

    目录布局::

        <round_dir>/<task_id>/
          round.json          # 开始/结束元数据
          report.jsonl        # 每行一条确认记录（同帧证据或 evidence_missing）
          evidence/<target_id>-<stamp>.jpg
          outbox_failures.jsonl  # 由 LanEventReporter 写入，与本轮同目录方便一起拷走

    不依赖调用方先 ``open_round``：如果 ``record_confirmation`` 先被调用（例如
    接线顺序或测试里没有显式开轮），会用当前 ``task_id`` 懒建目录，保证
    "确认了就一定有一行记录，哪怕图缺失"。
    """

    def __init__(self, root: str | Path, *, enabled: bool = True) -> None:
        self.root = Path(root)
        self.enabled = bool(enabled)
        self._lock = threading.RLock()
        self._current: dict[str, Any] | None = None
        self._round_no = 0
        self._counts = dict(written=0, missing=0)
        self._errors = 0

    @property
    def directory(self) -> Path | None:
        with self._lock:
            return self._current["directory"] if self._current else None

    def open_round(self, task_id: str, *, started_at_wall: float | None = None,
                   metadata: dict | None = None) -> Path | None:
        if not self.enabled:
            return None
        with self._lock:
            directory = self.root / task_id
            directory.mkdir(parents=True, exist_ok=True)
            (directory / "evidence").mkdir(exist_ok=True)
            self._round_no += 1
            self._counts = dict(written=0, missing=0)
            self._current = dict(task_id=task_id, round_no=self._round_no, directory=directory,
                                 started_at_wall=started_at_wall if started_at_wall is not None
                                 else time.time())
            round_meta = dict(schema=ROUND_SCHEMA, kind="round_start", task_id=task_id,
                              round_no=self._round_no,
                              started_at=self._current["started_at_wall"],
                              started_at_monotonic_s=time.monotonic(), **(metadata or {}))
            (directory / "round.json").write_text(
                json.dumps(round_meta, ensure_ascii=False, indent=2, default=str), encoding="utf-8")
            return directory

    def close_round(self, status: str, *, reason: str = "") -> dict | None:
        if not self.enabled:
            return None
        with self._lock:
            current = self._current
            if current is None:
                return None
            summary = dict(schema=ROUND_SCHEMA, kind="round_finish", task_id=current["task_id"],
                           round_no=current["round_no"], status=str(status), reason=str(reason),
                           started_at=current["started_at_wall"], finished_at=time.time(),
                           **self._counts)
            (current["directory"] / "round.json").write_text(
                json.dumps(summary, ensure_ascii=False, indent=2, default=str), encoding="utf-8")
            self._current = None
            return summary

    def record_confirmation(self, *, task_id: str, target_id: str, timestamp_s: float,
                            evidence: dict | None) -> dict:
        """写一条确认记录；同帧图可用则拷贝，否则标 ``evidence_missing``，不伪造。"""
        row = dict(schema=EVIDENCE_SCHEMA, kind=EVENT_TARGET_DETECTED, task_id=task_id,
                   target_id=target_id, timestamp_s=float(timestamp_s),
                   written_at=time.time(), written_at_monotonic_s=time.monotonic())
        with self._lock:
            if not self.enabled:
                row.update(evidence_missing=True, evidence_reason="feature_disabled")
                return row
            if self._current is None or self._current["task_id"] != task_id:
                self.open_round(task_id)
            current = self._current
            row["round_id"] = task_id
            row["round_no"] = current["round_no"]

        source = (evidence or {}).get("image_reference")
        bbox = (evidence or {}).get("bbox_xyxy")
        label = (evidence or {}).get("label")
        confidence = (evidence or {}).get("confidence")
        row.update(label=label, confidence=confidence, bbox_xyxy=list(bbox) if bbox else None)
        image_status, image_reason = self._copy_image(current["directory"], target_id,
                                                       timestamp_s, source)
        if image_status == "ok":
            relative = Path("evidence") / image_reason["filename"]
            row.update(evidence_missing=False, evidence_path=relative.as_posix(),
                       evidence_sha256=image_reason["sha256"],
                       evidence_image_timestamp_s=(evidence or {}).get("image_timestamp_s"),
                       evidence_source_camera=(evidence or {}).get("source_camera"),
                       evidence_reason=None)
        else:
            row.update(evidence_missing=True, evidence_path=None, evidence_sha256=None,
                       evidence_image_timestamp_s=None, evidence_source_camera=None,
                       evidence_reason=image_reason if isinstance(image_reason, str)
                       else image_reason.get("reason", "copy_failed"))

        with self._lock:
            try:
                _json_line(current["directory"] / "report.jsonl", row)
                if row["evidence_missing"]:
                    self._counts["missing"] += 1
                else:
                    self._counts["written"] += 1
            except OSError as error:
                self._errors += 1
                row["write_error"] = str(error)
        return row

    def _copy_image(self, directory: Path, target_id: str, timestamp_s: float,
                    source) -> tuple[str, Any]:
        """返回 ("ok", {"filename","sha256"}) 或 ("missing", reason)。"""
        if not source or not isinstance(source, str):
            return "missing", "no_image_reference"
        source_path = Path(source)
        if not source_path.is_file():
            return "missing", "source_file_not_found"
        stamp_tag = str(int(round(float(timestamp_s) * 1000)))
        filename = f"{target_id}-{stamp_tag}.jpg"
        target = directory / "evidence" / filename
        try:
            target.parent.mkdir(parents=True, exist_ok=True)
            temp = target.with_suffix(".tmp")
            shutil.copyfile(source_path, temp)
            temp.replace(target)
            return "ok", dict(filename=filename, sha256=_sha256(target))
        except OSError:
            return "missing", "copy_failed"

    def status(self) -> dict:
        with self._lock:
            current = self._current
            return dict(enabled=self.enabled, active=bool(current),
                        directory=str(current["directory"]) if current else "",
                        round_no=self._round_no, **self._counts, errors=self._errors)


class LanEventReporter:
    """局域网 HTTP 事件上报：独立线程 + 有界队列，永不阻塞调用方（含控制线程）。

    ``submit`` 只做入队，返回是否入队成功（队列满则计入 ``dropped``，本地证据
    已由 :class:`RoundEvidenceWriter` 单独落盘，不受这里影响）。worker 线程负责
    真实 HTTP 发送：失败重试 ``retries`` 次（``retry_backoff_s`` 逐级等待），
    全部失败后把整条事件（含 payload）追加写入本轮目录下的 ``outbox_failures.jsonl``，
    不静默丢弃。
    """

    def __init__(self, settings: dict, *, on_failure_path=None, event_sink=None) -> None:
        settings = dict(settings or {})
        self.enabled = settings.get("enabled", True) is not False and bool(settings.get("url"))
        self.url = str(settings.get("url") or "")
        self.method = str(settings.get("method") or "POST").upper()
        self.timeout_s = float(settings.get("timeout_s", 3.0))
        self.retries = max(0, int(settings.get("retries", 3)))
        self.retry_backoff_s = [float(value) for value in
                                (settings.get("retry_backoff_s") or (0.5, 2.0))]
        self.headers = dict(settings.get("headers") or {})
        self.auth = dict(settings.get("auth") or {})
        self.event_names = dict(settings.get("events") or {})
        self.field_map = dict(settings.get("field_map") or {})
        self.block_public = settings.get("block_public_destinations", True) is not False
        self._on_failure_path = on_failure_path
        self._event_sink = event_sink
        self._queue: deque = deque(maxlen=max(1, int(settings.get("queue_capacity", 64))))
        self._condition = threading.Condition()
        self._closed = False
        self._lock = threading.Lock()
        self._stats = dict(sent=0, failed=0, dropped=0, blocked=0)
        self._last_error = ""
        self._thread = threading.Thread(target=self._work, name="competition-report-sender",
                                        daemon=True)
        self._thread.start()

    def submit(self, event: str, payload: dict) -> bool:
        if event not in REPORT_EVENTS:
            raise ValueError("unknown competition report event: " + str(event))
        if not self.enabled:
            return False
        with self._condition:
            if self._closed:
                return False
            was_full = len(self._queue) == self._queue.maxlen
            self._queue.append((event, dict(payload)))
            self._condition.notify()
        if was_full:
            with self._lock:
                self._stats["dropped"] += 1
        return True

    def _emit(self, level: str, code: str, message: str, **detail) -> None:
        if self._event_sink is not None:
            try:
                self._event_sink(level, code, message, **detail)
            except Exception:
                pass

    def build_request(self, event: str, payload: dict) -> dict:
        """按配置把内部事件名/字段名映射成外发请求；未配置即原样透传，不猜官方字段。"""
        wire_event = self.event_names.get(event, event) or event
        body = {"event": wire_event}
        body.update({self.field_map.get(key, key): value for key, value in payload.items()
                     if key in FORWARDABLE_FIELDS})
        return dict(method=self.method, url=self.url, headers=self._headers(), body=body)

    def _headers(self) -> dict:
        headers = dict(self.headers)
        auth = self.auth
        scheme = str(auth.get("scheme") or "").lower()
        if scheme in ("bearer", "token"):
            token = self._secret(auth, "token")
            if token:
                headers[str(auth.get("header") or "Authorization")] = \
                    f"Bearer {token}" if scheme == "bearer" else token
        elif scheme == "basic":
            username = self._secret(auth, "username")
            password = self._secret(auth, "password")
            if username or password:
                import base64
                raw = f"{username}:{password}".encode("utf-8")
                headers["Authorization"] = "Basic " + base64.b64encode(raw).decode("ascii")
        return headers

    @staticmethod
    def _secret(auth: dict, name: str) -> str:
        """先读环境变量名（不落盘密钥），再退回配置里的字面值（仅供本地/测试用）。"""
        env_name = str(auth.get(name + "_env") or "")
        if env_name:
            import os
            value = os.environ.get(env_name, "")
            if value:
                return value
        return str(auth.get(name) or "")

    def _work(self):
        while True:
            with self._condition:
                self._condition.wait_for(lambda: self._queue or self._closed)
                if not self._queue:
                    return
                event, payload = self._queue.popleft()
            try:
                self._send(event, payload)
            except Exception as error:  # 网络栈抛出的任何异常都不能带崩 worker 线程
                self._record_failure(event, payload, str(error))

    def _send(self, event: str, payload: dict) -> None:
        from urllib.parse import urlsplit
        request = self.build_request(event, payload)
        if self.block_public and _is_public_destination(urlsplit(request["url"]).hostname or ""):
            with self._lock:
                self._stats["blocked"] += 1
            self._emit("warn", "report_blocked", "外发上报目标是公网 IP，已按局域网约束拦截",
                       url=request["url"], event=event)
            self._record_failure(event, payload, "blocked_public_destination")
            return
        body = json.dumps(request["body"], ensure_ascii=False, default=str).encode("utf-8")
        headers = dict(request["headers"])
        headers.setdefault("Content-Type", "application/json")
        last_error = ""
        for attempt in range(self.retries + 1):
            try:
                http_request = urllib.request.Request(request["url"], data=body,
                                                      headers=headers, method=request["method"])
                with urllib.request.urlopen(http_request, timeout=self.timeout_s) as response:
                    if 200 <= response.status < 300:
                        with self._lock:
                            self._stats["sent"] += 1
                        return
                    last_error = f"HTTP {response.status}"
            except (urllib.error.URLError, OSError, ValueError) as error:
                last_error = str(error)
            if attempt < self.retries:
                index = min(attempt, len(self.retry_backoff_s) - 1)
                time.sleep(self.retry_backoff_s[index] if self.retry_backoff_s else 0.)
        with self._lock:
            self._stats["failed"] += 1
            self._last_error = last_error
        self._record_failure(event, payload, last_error)

    def _record_failure(self, event: str, payload: dict, error: str) -> None:
        base = self._failure_base()
        if base is None:
            return
        try:
            _json_line(Path(base) / OUTBOX_FAILURES_FILENAME,
                       dict(schema=OUTBOX_SCHEMA, event=event, payload=payload,
                            error=str(error), failed_at=time.time()))
        except OSError:
            pass

    def _failure_base(self) -> Path | None:
        """外发失败落盘目录（本轮目录）；未接线时不落盘，只记内存 stats。"""
        value = self._on_failure_path() if callable(self._on_failure_path) else self._on_failure_path
        return Path(value) if value else None

    def shutdown(self, timeout=2.0) -> None:
        with self._condition:
            if self._closed:
                return
            self._closed = True
            self._condition.notify_all()
        self._thread.join(timeout=timeout)

    def status(self) -> dict:
        with self._lock:
            return dict(enabled=self.enabled, url=self.url, queued=len(self._queue),
                        **self._stats, last_error=self._last_error)
