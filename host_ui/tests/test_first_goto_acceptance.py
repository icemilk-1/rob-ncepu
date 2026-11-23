"""用虚拟时钟 + 假 WS/REST 跑通 first_goto_acceptance 的离线行为。"""
import asyncio
import json
from types import SimpleNamespace

import pytest

import host_ui.tools.first_goto_acceptance as module

REAL_SLEEP = asyncio.sleep


class World:
    def __init__(self, cap=2.0, reject_reason=""):
        self.clock = 100.0
        self.frames = 0
        self.cap = cap
        self.reject_reason = reject_reason
        self.armed = True
        self.estop = False
        self.stop_confirmed = False
        self.tasks_list = []
        self.sent = []
        self.ws_opened = False
        self.closed = False
        self.close_on_task_number = None
        self.task_count = 0

    async def skip(self, duration):
        self.clock += duration
        await REAL_SLEEP(0)

    def sleep_sync(self, duration):
        self.clock += duration

    # ------------------------------------------------------------------ REST
    def status(self):
        self.frames += 1
        return {
            "link": {"connected": True, "kind": "onboard", "last_frame_age_s": 0.01,
                     "detail": "fake"},
            "counters": {"frames": self.frames, "odometer_m": 0.0},
            "health": {"depth_age_s": 0.05, "armed": self.armed},
            "frame": {"basic": 6},
            "battery": {"percent": 86.0},
            "localization": {"valid": True},
            "safety": {"estop": self.estop, "output": {"linear": 0.0, "angular": 0.0}},
            "first_motion": {"active": True, "enabled": True,
                             "max_goto_distance_m": self.cap,
                             "min_battery_percent": 25.0},
            "pose": {"x": 0.0, "y": 0.0, "yaw_deg": 0.0},
        }

    def tasks(self):
        for task in self.tasks_list:
            if task["state"] == "running":
                task["_polls"] = task.get("_polls", 0) + 1
                if task["_polls"] >= 2:
                    task["state"] = "succeeded"
        return {"tasks": self.tasks_list,
                "last_stop": {"sdk_stop_confirmed": self.stop_confirmed}}

    # ------------------------------------------------------------------ WS
    def reply(self, message):
        self.sent.append(message)
        kind = message.get("type")
        if kind == "task":
            if message.get("command") == "CANCEL":
                for task in self.tasks_list:
                    if (task.get("task_id") == message.get("task_id")
                            and task.get("state") in ("accepted", "running", "paused")):
                        task["state"] = "cancelled"
                        return {"ok": True, "message": "任务已取消", "state": "cancelled"}
                return {"ok": False, "message": "任务不存在"}
            if self.reject_reason:
                return {"ok": False, "message": self.reject_reason, "state": "rejected"}
            self.task_count += 1
            self.tasks_list.append({"task_id": message["task_id"],
                                    "command_id": message["command_id"],
                                    "state": "running", "_polls": 0})
            if self.close_on_task_number == self.task_count:
                self.closed = True  # 模拟“新的客户端已连接”顶掉当前会话
            return {"ok": True, "message": "", "state": "running"}
        if kind == "claim_control":
            return {"ok": True, "message": "已取得操控权"}
        if kind == "disarm":
            self.armed = False
            self.stop_confirmed = True
            return {"ok": True, "message": "已解除使能"}
        if kind == "arm":
            self.armed = True
            return {"ok": True, "message": "已使能"}
        if kind in ("stop", "cancel", "estop", "estop_reset"):
            return {"ok": True, "message": "accepted"}
        return None


class FakeWebSocket:
    def __init__(self, world):
        self.world = world
        self.inbox = [json.dumps({"type": "hello", "data": {"client_id": 1}})]

    def __await__(self):
        async def _self():
            return self
        return _self().__await__()

    async def send(self, raw):
        if self.world.closed:
            raise RuntimeError("4001 新的客户端已连接")
        message = json.loads(raw)
        reply = self.world.reply(message)
        if reply is not None and "id" in message:
            self.inbox.append(json.dumps(dict(reply, type="ack", id=message["id"])))

    async def recv(self):
        if self.inbox:
            return self.inbox.pop(0)
        if self.world.closed:
            raise RuntimeError("4001 新的客户端已连接")
        await self.world.skip(0.05)
        return json.dumps({"type": "state", "data": {}})

    async def close(self):
        self.world.closed = True


class FakeResponse:
    def __init__(self, payload):
        self.payload = payload

    def raise_for_status(self):
        return None

    def json(self):
        return self.payload


class FakeClient:
    def __init__(self, world):
        self.world = world

    def __enter__(self):
        return self

    def __exit__(self, *args):
        return False

    def get(self, url, headers=None):
        if url.endswith("/api/tasks"):
            return FakeResponse(self.world.tasks())
        return FakeResponse(self.world.status())


def install(monkeypatch, world):
    async def fake_sleep(duration):
        await world.skip(duration)

    monkeypatch.setattr(module, "httpx", SimpleNamespace(Client=lambda **kwargs: FakeClient(world)))
    monkeypatch.setattr(module, "websockets", SimpleNamespace(
        connect=lambda *args, **kwargs: FakeWebSocket(world)))
    monkeypatch.setattr(module, "asyncio", SimpleNamespace(
        sleep=fake_sleep, wait_for=asyncio.wait_for, create_task=asyncio.create_task,
        run=asyncio.run))
    monkeypatch.setattr(module, "time", SimpleNamespace(
        monotonic=lambda: world.clock, sleep=world.sleep_sync,
        strftime=lambda fmt, *args: "virtual time", time=lambda: 1000.0,
        localtime=lambda *args: None))


def run_tool(monkeypatch, tmp_path, world, **overrides):
    install(monkeypatch, world)
    args = module.build_parser().parse_args(
        ["--base", "http://fake", "--out", str(tmp_path / "report.json")])
    for key, value in overrides.items():
        setattr(args, key, value)
    code = asyncio.run(module.run(args))
    return code, json.loads((tmp_path / "report.json").read_text(encoding="utf-8"))


def test_mid_run_connection_loss_still_writes_evidence(monkeypatch, tmp_path):
    world = World()
    world.close_on_task_number = 1   # 第一个 task 之后 WS 被“新客户端”顶掉
    code, report = run_tool(monkeypatch, tmp_path, world, allow_motion=True,
                            confirm=module.CONFIRM_TEXT)
    assert code == 1
    assert any(check["name"] == "运动验收中断" and not check["ok"]
               for check in report["checks"])
    assert report.get("motion") is None


def test_read_only_refusal_sends_no_motion(monkeypatch, tmp_path):
    world = World()
    code, report = run_tool(monkeypatch, tmp_path, world)
    assert code == 0
    assert not world.ws_opened and not world.sent
    assert report["grades"]["autonomous_goto_motion"] == "NEEDS-HW"
    assert any("DEFERRED" in value for value in report["grades"].values())


def test_motion_without_confirm_is_refused(monkeypatch, tmp_path):
    world = World()
    install(monkeypatch, world)
    args = module.build_parser().parse_args(
        ["--base", "http://fake", "--out", str(tmp_path / "report.json")])
    args.allow_motion, args.confirm = True, ""
    assert asyncio.run(module.run(args)) == 2
    assert not world.sent
    assert not (tmp_path / "report.json").exists()


def test_goto_payload_uses_paired_ids_and_polls_to_success(monkeypatch, tmp_path):
    world = World()
    code, report = run_tool(monkeypatch, tmp_path, world, allow_motion=True,
                            confirm=module.CONFIRM_TEXT, goto_only=True)
    assert code == 0, report["checks"]
    tasks = [message for message in world.sent if message.get("type") == "task"]
    assert len(tasks) == 1
    payload = tasks[0]
    assert payload["command"] == "GOTO"
    assert len(payload["task_id"]) == 32 and len(payload["command_id"]) == 32
    assert payload["x"] == pytest.approx(1.0) and payload["y"] == pytest.approx(0.0)
    assert report["motion"]["goto"]["state"] == "succeeded"
    assert report["motion"]["vendor_stop"]["ok"] is True
    assert report["grades"]["autonomous_goto_motion"] == "VERIFIED"


def test_distance_cap_rejection_reported_with_reason(monkeypatch, tmp_path):
    world = World(cap=2.0, reject_reason="first_motion_distance_cap")
    code, report = run_tool(monkeypatch, tmp_path, world, allow_motion=True,
                            confirm=module.CONFIRM_TEXT, goto_only=True, distance=3.0)
    assert code == 1
    names = {check["name"]: check for check in report["checks"]}
    assert names["验收距离不超过机侧上限"]["ok"] is False
    assert names["主 GOTO 任务受理"]["ok"] is False
    assert "first_motion_distance_cap" in names["主 GOTO 任务受理"]["detail"]
    assert report["motion"]["goto"]["state"] == "rejected"