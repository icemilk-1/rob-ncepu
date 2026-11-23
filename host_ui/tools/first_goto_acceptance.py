"""首次真机自主 GOTO 验收（Track 1 现场门禁），生成可归档证据。

安全设计（与 real_robot_acceptance.py 一致）：
* 默认 **只读**：只查链路/深度/电量/定位/first_motion profile，不发运动指令。
* 运动验收必须同时给出 ``--allow-motion`` 与 ``--confirm "现场有人监护"``。
* 距离默认 1.0 m，且不得超过机侧 ``/api/status`` 回显的
  ``first_motion.max_goto_distance_m``。
* 固定场景顺序：主 GOTO → 成功后退使能取厂商确认停车 → 断网停车 →
  操作者超时停车 →（可选）急停锁存/复位。断网场景故意断开 WS，由机载
  死手与租约超时兜底——这正是被测行为。
* 障碍停车一项按操作员 2026-11-21 决定显式记 DEFERRED，不写通过。

用法：
    python host_ui/tools/first_goto_acceptance.py \
        --base http://192.168.1.103:8720 --token $env:ONBOARD_TOKEN
    python host_ui/tools/first_goto_acceptance.py \
        --base http://192.168.1.103:8720 --token $env:ONBOARD_TOKEN \
        --allow-motion --confirm "现场有人监护" --distance 1.0
"""
from __future__ import annotations

import argparse
import asyncio
import json
import math
import sys
import time
import uuid
from pathlib import Path

try:  # The onboard venv ships websockets but not httpx; urllib keeps it runnable.
    import httpx
except ImportError:  # pragma: no cover - exercised on the robot
    httpx = None
import websockets

CONFIRM_TEXT = "现场有人监护"
# 20 s 姿态动作 + 5 s 机载回执宽限，再留轮询余量（与 real_robot_acceptance 一致）。
POSTURE_CONFIRM_TIMEOUT_S = 32.0
ARM_CONFIRM_TIMEOUT_S = 32.0
TASK_TIMEOUT_S = 150.0
STOP_CONFIRM_TIMEOUT_S = 6.0
LEASE_STOP_TIMEOUT_S = 8.0
TERMINAL_STATES = {"succeeded", "failed", "cancelled", "interrupted", "rejected"}


def goal_from_pose(pose: dict, distance: float, bearing_deg: float = 0.0) -> tuple[float, float]:
    """沿当前朝向（可加偏置角度）取直线目标点（地图坐标系）。"""
    x, y = float(pose["x"]), float(pose["y"])
    yaw = math.radians(float(pose.get("yaw_deg", 0.0) or 0.0) + float(bearing_deg))
    return x + distance * math.cos(yaw), y + distance * math.sin(yaw)


def find_task(payload: dict, task_id: str) -> dict | None:
    for task in (payload or {}).get("tasks") or []:
        if task.get("task_id") == task_id:
            return task
    return None


def zero_output(snapshot: dict) -> bool:
    output = (snapshot.get("safety") or {}).get("output") or {}
    return (abs(float(output.get("linear", 0) or 0)) < 1e-6
            and abs(float(output.get("angular", 0) or 0)) < 1e-6)


class FirstGoto:
    def __init__(self, base: str, token: str = "", distance: float = 1.0,
                 poll_s: float = 0.25, bearing_deg: float = 0.0) -> None:
        self.base = base.rstrip("/")
        self.token = token
        self.distance = float(distance)
        self.bearing_deg = float(bearing_deg)
        self.bearing_used = self.bearing_deg
        self.poll_s = float(poll_s)
        self.checks: list[dict] = []
        self.profile: dict = {}
        self.started = time.time()

    # ------------------------------------------------------------------ 传输
    def _headers(self) -> dict:
        return {"X-Auth-Token": self.token} if self.token else {}

    def _get(self, path: str) -> dict:
        url = f"{self.base}{path}"
        if httpx is not None:
            with httpx.Client(timeout=8, trust_env=False) as client:
                response = client.get(url, headers=self._headers())
                response.raise_for_status()
                return response.json()
        import urllib.request
        request = urllib.request.Request(url, headers=self._headers())
        with urllib.request.urlopen(request, timeout=8) as response:
            return json.loads(response.read().decode("utf-8"))

    def status(self) -> dict:
        return self._get("/api/status")

    def tasks(self) -> dict:
        return self._get("/api/tasks")

    @property
    def ws_url(self) -> str:
        url = self.base.replace("http://", "ws://").replace("https://", "wss://")
        return url + "/ws" + (f"?token={self.token}" if self.token else "")

    async def _recv_until(self, ws, predicate, timeout: float) -> dict:
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            raw = await asyncio.wait_for(ws.recv(), timeout=timeout)
            message = json.loads(raw)
            if predicate(message):
                return message
        raise AssertionError("等待消息超时")

    async def _request(self, ws, payload: dict, timeout: float = 15.0) -> dict:
        payload = dict(payload, id=uuid.uuid4().hex)
        await ws.send(json.dumps(payload))
        return await self._recv_until(
            ws, lambda m: m.get("type") == "ack" and m.get("id") == payload["id"], timeout)

    async def _heartbeat_loop(self, ws) -> None:
        while True:
            try:
                await ws.send(json.dumps({"type": "heartbeat"}))
            except Exception:  # noqa: BLE001 - 连接断开由场景逻辑判定
                return
            await asyncio.sleep(1.0)

    def check(self, name: str, ok: bool, detail: str = "") -> bool:
        self.checks.append({"name": name, "ok": bool(ok), "detail": detail,
                            "at": round(time.time(), 3)})
        print(f"[{'PASS' if ok else 'FAIL'}] {name} {detail}".rstrip())
        return ok

    # ------------------------------------------------------------------ 只读
    def read_only(self) -> dict:
        started = self.status()
        time.sleep(1.0)
        later = self.status()
        link = later.get("link") or {}
        health = later.get("health") or {}
        frame = later.get("frame") or {}
        battery = later.get("battery") or {}
        localization = later.get("localization") or {}
        self.profile = later.get("first_motion") or {}
        frames_before = (started.get("counters") or {}).get("frames", 0)
        frames_after = (later.get("counters") or {}).get("frames", 0)
        self.check("链路连接", bool(link.get("connected")),
                   f"kind={link.get('kind')} detail={link.get('detail')}")
        self.check("状态帧增长", frames_after > frames_before,
                   f"{frames_before} -> {frames_after}")
        age = link.get("last_frame_age_s")
        self.check("状态帧龄 ≤1.0s", age is not None and age <= 1.0, f"age={age} s")
        depth = health.get("depth_age_s")
        self.check("深度心跳 ≤0.5s", depth is not None and depth <= 0.5, f"depth_age={depth} s")
        self.check("定位有效", bool(localization.get("valid")),
                   f"reason={localization.get('reason')}")
        self.check("急停未锁存", not (later.get("safety") or {}).get("estop"),
                   f"estop={(later.get('safety') or {}).get('estop')}")
        floor = float(self.profile.get("min_battery_percent", 0) or 0)
        percent = battery.get("percent")
        if floor > 0:
            self.check("电量满足首动下限", percent is not None and percent >= floor,
                       f"{percent}% ≥ {floor:g}%")
        else:
            self.check("电量门禁", True, f"{percent}%（阶段门禁已关闭）")
        active = bool(self.profile.get("active"))
        self.check("first_motion profile 生效", active,
                   json.dumps(self.profile, ensure_ascii=False))
        if active:
            cap = float(self.profile.get("max_goto_distance_m", 0) or 0)
            if cap > 0:
                self.check("验收距离不超过机侧上限", self.distance <= cap,
                           f"distance={self.distance:g} m cap={cap:g} m")
            else:
                self.check("距离门禁", True, "阶段距离上限已关闭")
        return {"link": {"kind": link.get("kind"), "age_s": age},
                "health": health, "battery": battery, "basic": frame.get("basic"),
                "first_motion": self.profile}

    # ------------------------------------------------------------------ 运动共用
    async def _prepare_motion(self, ws) -> None:
        snapshot = self.status()
        if (snapshot.get("safety") or {}).get("estop"):
            self.check("急停未锁存", False, "先人工复位急停再运行运动验收")
            raise RuntimeError("estop latched")
        basic = (snapshot.get("frame") or {}).get("basic")
        if basic == 1:
            ack = await self._request(ws, {"type": "posture", "action": "stand"},
                                      POSTURE_CONFIRM_TIMEOUT_S)
            self.check("起立请求", ack.get("ok"), ack.get("message", ""))
            deadline = time.monotonic() + POSTURE_CONFIRM_TIMEOUT_S
            while time.monotonic() < deadline:
                basic = ((self.status().get("frame") or {}).get("basic"))
                if basic == 6:
                    break
                await asyncio.sleep(self.poll_s)
            self.check("起立确认 basic=6", basic == 6, f"basic={basic}")
        # Always re-acquire: after a disconnect the firmware may still read
        # armed while the onboard bridge lease is gone.
        already_armed = (snapshot.get("health") or {}).get("armed") is True
        ack = await self._request(ws, {"type": "arm"}, ARM_CONFIRM_TIMEOUT_S)
        self.check("使能请求", bool(ack.get("ok")) or already_armed,
                   ack.get("message", ""))
        deadline = time.monotonic() + ARM_CONFIRM_TIMEOUT_S
        armed = False
        while time.monotonic() < deadline:
            snapshot = self.status()
            armed = (snapshot.get("health") or {}).get("armed") is True
            if armed:
                break
            await asyncio.sleep(self.poll_s)
        self.check("使能确认", armed,
                   json.dumps(snapshot.get("execution"), ensure_ascii=False)[:200])
        if not armed:
            raise RuntimeError("arm not confirmed")

    async def _cancel_active(self, ws) -> None:
        payload = self.tasks()
        active_id = payload.get("active_task_id")
        for task in payload.get("tasks") or []:
            if task.get("task_id") == active_id and task.get("state") in (
                    "accepted", "running", "paused"):
                # CANCEL 走与 GOTO 相同的任务报文契约（task/command），并且必须
                # 携带被取消任务自己的 task_id；command_id 每次新生成。
                ack = await self._request(ws, {"type": "task", "command": "CANCEL",
                                               "task_id": task["task_id"],
                                               "command_id": uuid.uuid4().hex}, 15.0)
                self.check("清理前一任务", bool(ack.get("ok")), ack.get("message", ""))
                return

    def _target(self) -> tuple[float, float] | None:
        pose = self.status().get("pose")
        if not isinstance(pose, dict) or "x" not in pose or "y" not in pose:
            return None
        return goal_from_pose(pose, self.distance, self.bearing_used)

    async def _submit_goto(self, ws, label: str, distance: float | None = None):
        """提交 GOTO；目标点落入膨胀区时按 ±10°/±20° 逐个换点重试。

        每次尝试都是一次真实的准入请求（同一条 SafetyCore/执行门禁链），
        只用 bearing 偏置调整目标点，不改变任何安全语义。
        """
        distance = self.distance if distance is None else float(distance)
        bearings = [self.bearing_deg]
        for delta in (10.0, -10.0, 20.0, -20.0):
            bearings.append(self.bearing_deg + delta)
        attempts = []
        last = None
        for bearing in bearings:
            pose = self.status().get("pose")
            if not isinstance(pose, dict) or "x" not in pose:
                return None
            target = goal_from_pose(pose, distance, bearing)
            task_id = uuid.uuid4().hex
            ack = await self._request(ws, {"type": "task", "command": "GOTO",
                                           "task_id": task_id,
                                           "command_id": uuid.uuid4().hex,
                                           "x": target[0], "y": target[1]}, 25.0)
            message = str(ack.get("message") or "")
            attempts.append({"bearing_deg": round(bearing, 1),
                             "target": [round(v, 3) for v in target],
                             "ok": bool(ack.get("ok")), "message": message[:80]})
            last = (task_id, target, ack, bearing, attempts)
            if ack.get("ok") or "goal_blocked" not in message:
                return last
        return last

    async def _wait_running(self, task_id: str, timeout: float = 60.0) -> dict | None:
        deadline = time.monotonic() + timeout
        task = None
        while time.monotonic() < deadline:
            task = find_task(self.tasks(), task_id)
            if task and task.get("state") not in (None, "accepted"):
                return task
            await asyncio.sleep(self.poll_s)
        return task

    # ------------------------------------------------------------------ 场景：主 GOTO
    async def _goto_scenario(self, ws, label: str) -> dict:
        record: dict = {"label": label, "ok": False}
        submission = await self._submit_goto(ws, label)
        if submission is None:
            self.check(f"{label} 定位可用", False, "无地图位姿，无法生成目标")
            return record
        task_id, target, ack, bearing, attempts = submission
        record.update(task_id=task_id, target=[round(value, 3) for value in target],
                      bearing_deg=round(bearing, 1), attempts=attempts)
        record["ack"] = ack
        self.check(f"{label} 任务受理", bool(ack.get("ok")), ack.get("message", ""))
        if not ack.get("ok"):
            record["state"] = ack.get("state")
            if ack.get("start_diagnosis"):
                record["start_diagnosis"] = ack["start_diagnosis"]
            return record
        if ack.get("ok"):
            self.bearing_used = bearing
        trail = []
        deadline = time.monotonic() + TASK_TIMEOUT_S
        task = None
        while time.monotonic() < deadline:
            snapshot = self.status()
            pose = snapshot.get("pose")
            if isinstance(pose, dict) and "x" in pose:
                trail.append([round(pose["x"], 3), round(pose["y"], 3)])
            task = find_task(self.tasks(), task_id)
            if task and task.get("state") in TERMINAL_STATES:
                break
            await asyncio.sleep(self.poll_s)
        state = (task or {}).get("state")
        record.update(state=state, result=(task or {}).get("result"), trail=trail[-400:])
        succeeded = state == "succeeded"
        self.check(f"{label} 到点 succeeded", succeeded, f"state={state} result={(task or {}).get('result')}")
        if succeeded and isinstance(self.status().get("pose"), dict):
            stop_pose = self.status()["pose"]
            await asyncio.sleep(0.8)
            settled = self.status()
            after = settled.get("pose") or {}
            moved = None
            if {"x", "y"} <= after.keys():
                moved = math.hypot(after["x"] - stop_pose["x"], after["y"] - stop_pose["y"])
            self.check(f"{label} 停车距离记录", True,
                       "未测得位移" if moved is None else f"{moved:.3f} m（判据待现场标定）")
            record["stop_distance_m"] = None if moved is None else round(moved, 3)
            record["zero_after_stop"] = zero_output(settled)
            self.check(f"{label} 停车后零速", zero_output(settled),
                       json.dumps((settled.get("safety") or {}).get("output"), ensure_ascii=False))
        record["ok"] = succeeded
        return record

    async def _vendor_stop(self, ws) -> dict:
        # 到点成功时 runtime 保持租约、不产生 stop_id，sdk_stop_confirmed 只有
        # 在显式退使能（revoke → 桥 stop）后才会置真。
        ack = await self._request(ws, {"type": "disarm"}, 15.0)
        self.check("成功后退使能", ack.get("ok"), ack.get("message", ""))
        deadline = time.monotonic() + STOP_CONFIRM_TIMEOUT_S
        last_stop: dict = {}
        while time.monotonic() < deadline:
            last_stop = self.tasks().get("last_stop") or {}
            if last_stop.get("sdk_stop_confirmed") is True:
                break
            await asyncio.sleep(self.poll_s)
        confirmed = last_stop.get("sdk_stop_confirmed") is True
        self.check("厂商确认停车 (sdk_stop_confirmed)", confirmed,
                   json.dumps(last_stop, ensure_ascii=False)[:300])
        return {"ok": confirmed, "last_stop": last_stop}

    # ------------------------------------------------------------------ 场景：断网停车
    async def _network_loss_scenario(self, ws) -> dict:
        record: dict = {"label": "断网停车", "ok": False}
        # 用短距离保证“行进中断连”可复现（2 m 目标可能在断连前就到达）。
        submission = await self._submit_goto(ws, "断网停车", distance=0.6)
        if submission is None:
            self.check("断网停车 定位可用", False, "无地图位姿")
            return record
        task_id, target, ack, bearing, attempts = submission
        self.check("断网停车 任务受理", bool(ack.get("ok")), ack.get("message", ""))
        if not ack.get("ok"):
            record["state"] = ack.get("state")
            return record
        task = await self._wait_running(task_id)
        if task is None or task.get("state") != "running":
            self.check("断网停车 进入 running", False, f"state={(task or {}).get('state')}")
            return record
        started = time.monotonic()
        await ws.close()  # 不给 stop 机会：模拟链路/控制台丢失
        deadline = started + LEASE_STOP_TIMEOUT_S
        paused = None
        zero = False
        while time.monotonic() < deadline:
            snapshot = self.status()
            zero = zero_output(snapshot)
            task = find_task(self.tasks(), task_id)
            if task and task.get("state") == "paused" and zero:
                paused = task
                break
            await asyncio.sleep(self.poll_s)
        latency = round(time.monotonic() - started, 2)
        ok = paused is not None
        final_state = (paused or task or {}).get("state")
        self.check("断网后零速+任务暂停", ok,
                   f"reason={(paused or {}).get('result')} state={final_state} 用时={latency}s")
        record.update(ok=ok, state=final_state,
                      reason=(paused or {}).get("result"), zero=zero, latency_s=latency)
        return record

    # ------------------------------------------------------------------ 场景：操作者超时
    async def _operator_timeout_scenario(self) -> dict:
        record: dict = {"label": "操作者超时停车", "ok": False}
        ws = await websockets.connect(self.ws_url, max_size=32 * 1024 * 1024)
        try:
            await self._recv_until(ws, lambda m: m.get("type") == "hello", 10.0)
            ack = await self._request(ws, {"type": "claim_control"}, 10.0)
            self.check("超时场景 取得操控权", ack.get("ok"), ack.get("message", ""))
            await self._cancel_active(ws)
            await self._prepare_motion(ws)
            submission = await self._submit_goto(ws, "超时场景")
            if submission is None:
                self.check("超时场景 定位可用", False, "无地图位姿")
                return record
            task_id, target, ack, bearing, attempts = submission
            self.check("超时场景 任务受理", bool(ack.get("ok")), ack.get("message", ""))
            if not ack.get("ok"):
                record["state"] = ack.get("state")
                return record
            task = await self._wait_running(task_id)
            if task is None or task.get("state") != "running":
                self.check("超时场景 进入 running", False, f"state={(task or {}).get('state')}")
                return record
            # 心跳缺席：只轮询 REST（不刷新租约），由机载 nav_operator_timeout 兜底。
            started = time.monotonic()
            deadline = started + LEASE_STOP_TIMEOUT_S
            paused = None
            while time.monotonic() < deadline:
                snapshot = self.status()
                task = find_task(self.tasks(), task_id)
                if (task and task.get("state") == "paused"
                        and zero_output(snapshot)):
                    paused = task
                    break
                await asyncio.sleep(self.poll_s)
            latency = round(time.monotonic() - started, 2)
            ok = paused is not None
            self.check("操作者超时后零速+任务暂停", ok,
                       f"reason={(paused or {}).get('result')} 用时={latency}s")
            record.update(ok=ok, state=(paused or {}).get("state"),
                          reason=(paused or {}).get("result"), latency_s=latency)
            await self._request(ws, {"type": "stop"}, 10.0)
            await self._request(ws, {"type": "disarm"}, 15.0)
            return record
        finally:
            try:
                await ws.close()
            except Exception:  # noqa: BLE001 - 已关闭连接
                pass

    # ------------------------------------------------------------------ 场景：急停
    async def _estop_scenario(self) -> dict:
        record: dict = {"label": "急停锁存/复位", "ok": False}
        ws = await websockets.connect(self.ws_url, max_size=32 * 1024 * 1024)
        try:
            await self._recv_until(ws, lambda m: m.get("type") == "hello", 10.0)
            await self._request(ws, {"type": "claim_control"}, 10.0)
            ack = await self._request(ws, {"type": "estop", "engaged": True,
                                           "reason": "首次 GOTO 验收脚本急停"}, 10.0)
            self.check("软件急停", ack.get("ok"), ack.get("message", ""))
            deadline = time.monotonic() + 3.0
            latched = False
            while time.monotonic() < deadline:
                snapshot = self.status()
                latched = bool((snapshot.get("safety") or {}).get("estop"))
                if latched:
                    break
                await asyncio.sleep(0.1)
            self.check("急停锁存确认", latched,
                       json.dumps((snapshot.get("safety") or {}).get("output"), ensure_ascii=False))
            ack = await self._request(ws, {"type": "estop_reset", "hold_s": 2.0,
                                           "recover_protection": True}, 15.0)
            self.check("急停复位", ack.get("ok"), ack.get("message", ""))
            deadline = time.monotonic() + 10.0
            cleared = False
            while time.monotonic() < deadline:
                if not (self.status().get("safety") or {}).get("estop"):
                    cleared = True
                    break
                await asyncio.sleep(self.poll_s)
            self.check("急停解除确认", cleared, "固件保护态恢复效果需现场目视确认（NEEDS-HW）")
            record.update(ok=cleared)
            return record
        finally:
            try:
                await ws.close()
            except Exception:  # noqa: BLE001 - 已关闭连接
                pass

    # ------------------------------------------------------------------ 主流程
    async def motion(self, goto_only: bool = False, estop_check: bool = False) -> dict:
        record: dict = {}
        ws = await websockets.connect(self.ws_url, max_size=32 * 1024 * 1024)
        try:
            await self._recv_until(ws, lambda m: m.get("type") == "hello", 10.0)
            ack = await self._request(ws, {"type": "claim_control"}, 10.0)
            self.check("取得操控权", ack.get("ok"), ack.get("message", ""))
            heartbeat = asyncio.create_task(self._heartbeat_loop(ws))
            try:
                await self._cancel_active(ws)
                await self._prepare_motion(ws)
                record["goto"] = await self._goto_scenario(ws, "主 GOTO")
                if record["goto"].get("state") == "succeeded":
                    record["vendor_stop"] = await self._vendor_stop(ws)
                if record["goto"].get("state") == "succeeded" and not goto_only:
                    await self._prepare_motion(ws)
                    record["network_loss"] = await self._network_loss_scenario(ws)
            finally:
                heartbeat.cancel()
        finally:
            try:
                await ws.close()
            except Exception:  # noqa: BLE001 - 场景可能已主动断开
                pass
        if not goto_only and (record.get("goto") or {}).get("state") == "succeeded":
            record["operator_timeout"] = await self._operator_timeout_scenario()
        if estop_check:
            record["estop"] = await self._estop_scenario()
        return record

    # ------------------------------------------------------------------ 汇总
    def finish(self, extra: dict, output: Path) -> int:
        failed = [check for check in self.checks if not check["ok"]]
        goto = (extra.get("motion") or {}).get("goto") or {}
        vendor_stop = (extra.get("motion") or {}).get("vendor_stop") or {}
        goto_verified = (goto.get("state") == "succeeded"
                         and vendor_stop.get("ok") is True)
        report = {
            "started_at": time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(self.started)),
            "base": self.base,
            "distance_m": self.distance,
            "first_motion": self.profile,
            "checks": self.checks,
            "passed": len(self.checks) - len(failed),
            "failed": len(failed),
            "grades": {
                "autonomous_goto_motion": ("VERIFIED" if goto_verified else "NEEDS-HW"),
                "manual_teleop_link": "VERIFIED 2026-11-21 (两小时交付记录)",
                "obstacle_stop": ("DEFERRED（操作员 2026-11-21 决定关闭障碍门禁，"
                                  "探索前部署 obstacle_sensor_node + 标定）"),
            },
            **extra,
        }
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
        summary = output.with_suffix(".md")
        lines = [f"# 首次真机 GOTO 验收（{report['started_at']}）", "",
                 f"- 目标地址：`{self.base}`", f"- 距离：{self.distance:g} m",
                 f"- 结果：**{report['passed']} 通过 / {report['failed']} 失败**",
                 f"- 分级：自主 GOTO 运动 **{report['grades']['autonomous_goto_motion']}**；"
                 f"障碍停车 {report['grades']['obstacle_stop']}", "",
                 "| 检查项 | 结果 | 说明 |", "| --- | --- | --- |"]
        for check in self.checks:
            lines.append(f"| {check['name']} | {'PASS' if check['ok'] else 'FAIL'} "
                         f"| {check['detail'] or ''} |")
        summary.write_text("\n".join(lines) + "\n", encoding="utf-8")
        print(f"\n结果：{report['passed']} 通过 / {report['failed']} 失败")
        print(f"记录：{output}\n摘要：{summary}")
        return 0 if not failed else 1


async def run(args) -> int:
    tool = FirstGoto(args.base, args.token, args.distance, poll_s=args.poll,
                     bearing_deg=args.bearing_deg)
    read_only = tool.read_only()
    extra: dict = {"read_only": read_only}
    if args.allow_motion:
        if args.confirm != CONFIRM_TEXT:
            print(f'拒绝执行运动验收：必须同时传入 --allow-motion 与 --confirm "{CONFIRM_TEXT}"')
            return 2
        try:
            extra["motion"] = await tool.motion(goto_only=args.goto_only,
                                                estop_check=args.estop_check)
        except Exception as error:  # noqa: BLE001 - partial evidence must still land
            tool.check("运动验收中断", False, "%s: %s" % (type(error).__name__, error))
    output = Path(args.out or
                  f"tmp/first_goto_{time.strftime('%Y%m%d_%H%M%S')}.json")
    return tool.finish(extra, output)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Lite2 首次真机 GOTO 验收")
    parser.add_argument("--base", default="http://127.0.0.1:8710")
    parser.add_argument("--token", default="")
    parser.add_argument("--out", default=None)
    parser.add_argument("--distance", type=float, default=1.0,
                        help="GOTO 直线距离（默认 1.0 m，不得超过机侧上限）")
    parser.add_argument("--poll", type=float, default=0.25, help="状态轮询间隔（秒）")
    parser.add_argument("--bearing-deg", type=float, default=0.0,
                        help="目标相对当前朝向的偏置角（度），用于走廊轴向与机头不一致时")
    parser.add_argument("--allow-motion", action="store_true",
                        help="允许站/使能/GOTO/断网/超时场景（需现场监护）")
    parser.add_argument("--confirm", default="",
                        help=f'现场确认文本，必须是 "{CONFIRM_TEXT}"')
    parser.add_argument("--goto-only", action="store_true",
                        help="只跑主 GOTO，不跑断网/操作者超时场景")
    parser.add_argument("--estop-check", action="store_true",
                        help="追加急停锁存/复位检查（固件恢复需现场目视，记 NEEDS-HW）")
    return parser


if __name__ == "__main__":
    sys.exit(asyncio.run(run(build_parser().parse_args())))