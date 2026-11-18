"""Durable task and command identities for the onboard navigation process."""
from __future__ import annotations

import copy
import hashlib
import json
import os
import tempfile
import threading
import time
from pathlib import Path


TERMINAL_STATES = {"succeeded", "cancelled", "failed", "interrupted", "rejected"}


class MissionLedger:
    """Reserve commands durably before executing an operation once.

    A process restart interrupts unfinished tasks and commands. Repeating an old
    command retrieves its recorded result and never replays a motion operation.
    """

    def __init__(self, path: Path | str):
        self.path = Path(path)
        self.lock = threading.RLock()
        self.data = {"schema": "lite2-onboard-tasks-v1", "tasks": {}, "commands": {},
                     "targets": {}, "active_task_id": None}
        if self.path.exists():
            self.data = json.loads(self.path.read_text(encoding="utf-8"))
            if self.data.get("schema") != "lite2-onboard-tasks-v1":
                raise ValueError("Unsupported onboard task ledger")
            self.data.setdefault("targets", {})
            for task in self.data["tasks"].values():
                if task["state"] not in TERMINAL_STATES:
                    task.update(state="interrupted", result="process_restart", updated_wall_s=time.time())
            for command in self.data["commands"].values():
                if command.get("pending"):
                    command.update(pending=False, response={"ok": False, "state": "interrupted",
                                   "message": "进程重启，指令执行结果需人工核对"})
            self.data["active_task_id"] = None
            self._save()

    def _save(self):
        self.path.parent.mkdir(parents=True, exist_ok=True)
        descriptor, temporary = tempfile.mkstemp(prefix=".tasks-", dir=self.path.parent)
        try:
            with os.fdopen(descriptor, "w", encoding="utf-8") as target:
                json.dump(self.data, target, ensure_ascii=False, allow_nan=False, indent=2)
                target.flush()
                os.fsync(target.fileno())
            os.replace(temporary, self.path)
        finally:
            if os.path.exists(temporary):
                os.unlink(temporary)

    def execute(self, request: dict, action):
        task_id, command_id = request.get("task_id"), request.get("command_id")
        if not all(isinstance(value, str) and 0 < len(value) <= 128 for value in (task_id, command_id)):
            return {"ok": False, "message": "task_id 和 command_id 必须是 1 至 128 字符的字符串"}
        encoded = json.dumps(request, sort_keys=True, separators=(",", ":"), allow_nan=False)
        digest = hashlib.sha256(encoded.encode("utf-8")).hexdigest()
        with self.lock:
            previous = self.data["commands"].get(command_id)
            if previous is not None:
                if previous["digest"] != digest:
                    return {"ok": False, "message": "command_id 已用于不同指令", "conflict": True}
                response = copy.deepcopy(previous.get("response") or {"ok": False, "message": "指令处理中"})
                response["duplicate"] = True
                return response
            self.data["commands"][command_id] = {"digest": digest, "task_id": task_id,
                "pending": True, "received_wall_s": time.time()}
            self._save()
            try:
                response = dict(action(request))
            except Exception as error:
                # Persist a failure, including for a partially completed operation.
                response = {"ok": False, "message": str(error), "state": "failed"}
            response.update(task_id=task_id, command_id=command_id)
            self.data["commands"][command_id].update(pending=False, response=copy.deepcopy(response))
            self._save()
            return response

    def put_task(self, task_id: str, kind: str, request: dict, state: str, result=""):
        with self.lock:
            self.data["tasks"][task_id] = dict(task_id=task_id, kind=kind, request=copy.deepcopy(request),
                state=state, result=result, created_wall_s=time.time(), updated_wall_s=time.time())
            if state not in TERMINAL_STATES:
                self.data["active_task_id"] = task_id
            self._save()

    def transition(self, task_id: str, state: str, result=""):
        with self.lock:
            task = self.data["tasks"].get(task_id)
            if task is None:
                return
            task.update(state=state, result=result, updated_wall_s=time.time())
            if state in TERMINAL_STATES and self.data["active_task_id"] == task_id:
                self.data["active_task_id"] = None
            self._save()

    def task(self, task_id=None):
        with self.lock:
            selected = task_id or self.data["active_task_id"]
            return copy.deepcopy(self.data["tasks"].get(selected))

    def snapshot(self):
        with self.lock:
            return {"active_task_id": self.data["active_task_id"],
                    "tasks": copy.deepcopy(list(self.data["tasks"].values()))}

    def record_target(self, task_id: str, record: dict):
        """Durably upsert a confirmed target without counting duplicate reports."""
        target_id = record.get("target_id")
        if not isinstance(target_id, str) or not target_id:
            raise ValueError("target_id is required for a target record")
        key = task_id + ":" + target_id
        with self.lock:
            previous = self.data.setdefault("targets", {}).get(key, {})
            merged = copy.deepcopy(previous)
            for field, value in record.items():
                if value is not None or field not in merged:
                    merged[field] = copy.deepcopy(value)
            merged.update(task_id=task_id, target_id=target_id, report_count=1)
            self.data["targets"][key] = merged
            self._save()
            return copy.deepcopy(merged)

    def target_records(self, task_id=None):
        with self.lock:
            values = self.data.setdefault("targets", {}).values()
            return copy.deepcopy([value for value in values
                                  if task_id is None or value.get("task_id") == task_id])
