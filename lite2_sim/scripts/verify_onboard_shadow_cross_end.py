#!/usr/bin/env python3
"""Verify the existing HTTP/WS contract from a Windows Python client.

Point this at the WSL loopback-forwarded service while the deterministic WSL
IPC replay is running. It submits only shadow tasks and never sends actuator
commands.
"""
import argparse
import asyncio
import json
from pathlib import Path
import time
import uuid

import httpx
import websockets


ROOT = Path(__file__).resolve().parents[2]


def accepts_identity(health, expected):
    actual = health.get("build_identity")
    return isinstance(actual, str) and bool(actual) and actual == expected


async def recv_until(ws, predicate, label, timeout=8.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        message = json.loads(await asyncio.wait_for(ws.recv(), timeout=max(.1, deadline - time.monotonic())))
        if predicate(message):
            return message
    raise RuntimeError("missing WebSocket message: " + label)


async def open_claim(base_ws):
    ws = await websockets.connect(base_ws, open_timeout=8, close_timeout=2, max_size=8 * 1024 * 1024)
    hello = await recv_until(ws, lambda message: message.get("type") == "hello", "hello")
    data = hello.get("data") or {}
    client_session = data.get("client_session")
    if not isinstance(client_session, str) or not client_session:
        await ws.close()
        raise RuntimeError("hello did not contain client_session")
    claim_id = "verify-claim-" + uuid.uuid4().hex
    await ws.send(json.dumps({"type": "claim_control", "id": claim_id}))
    claim = await recv_until(ws, lambda message: message.get("type") == "ack"
                             and message.get("id") == claim_id, "claim ack")
    if not claim.get("ok"):
        await ws.close()
        raise RuntimeError("control claim rejected: " + json.dumps(claim, ensure_ascii=False))
    return ws, client_session, hello


async def heartbeat(ws, stopping):
    while not stopping.is_set():
        await ws.send(json.dumps({"type": "heartbeat", "t": time.time()}))
        await asyncio.sleep(.2)


async def verify(args):
    base_http = args.url.rstrip("/")
    base_ws = base_http.replace("https://", "wss://", 1).replace("http://", "ws://", 1) + "/ws"
    result = {"endpoint": base_http, "client_platform": "windows"}

    async with httpx.AsyncClient(base_url=base_http, timeout=5.0) as api:
        health_response = await api.get("/api/health")
        health_response.raise_for_status()
        health = health_response.json()
        actual_identity = health.get("build_identity")
        expected = args.expected_identity or actual_identity
        result.update(http_health_status=health_response.status_code,
                      build_identity=actual_identity,
                      identity_match=accepts_identity(health, expected),
                      identity_mismatch_locally_rejected=not accepts_identity(
                          health, str(expected) + "-mismatch"),
                      runtime=health.get("runtime"),
                      link=health.get("link"))
        if not result["identity_match"]:
            raise RuntimeError("build_identity mismatch; refusing to submit a task")
        if not result["identity_mismatch_locally_rejected"]:
            raise RuntimeError("identity verifier accepted a deliberately mismatched value")
        if not isinstance(actual_identity, str) or not actual_identity:
            raise RuntimeError("/api/health did not expose build_identity")
        if (health.get("runtime") or {}).get("motion_output_enabled") is not False:
            raise RuntimeError("Runtime does not report shadow-only output")

        unauthenticated = await api.post("/api/tasks", json={
            "command": "GOTO", "task_id": "must-not-submit", "command_id": "must-not-submit",
            "x": args.goal_x, "y": args.goal_y})
        unauthenticated_payload = unauthenticated.json()
        result["missing_control_session"] = {
            "http_status": unauthenticated.status_code,
            "ok": unauthenticated_payload.get("ok"),
            "message": unauthenticated_payload.get("message"),
        }
        if unauthenticated.status_code != 200 or unauthenticated_payload.get("ok") is not False:
            raise RuntimeError("missing operator claim was not rejected with the existing business response contract")

        ws, session, hello = await open_claim(base_ws)
        result["websocket_hello"] = {"type": hello.get("type"),
                                     "client_id": (hello.get("data") or {}).get("client_id"),
                                     "client_session_present": bool(session)}
        heartbeat_stop = asyncio.Event()
        heartbeat_task = asyncio.create_task(heartbeat(ws, heartbeat_stop))
        try:
            stale_session = await api.post("/api/tasks", json={
                "command": "GOTO", "task_id": "stale-session-must-not-submit",
                "command_id": "stale-session-must-not-submit", "x": args.goal_x, "y": args.goal_y},
                headers={"X-Control-Session": session + "-stale"})
            stale_payload = stale_session.json()
            result["stale_control_session"] = {"http_status": stale_session.status_code,
                                                "ok": stale_payload.get("ok"),
                                                "message": stale_payload.get("message")}
            if stale_session.status_code != 409 or stale_payload.get("ok") is not False:
                raise RuntimeError("mismatched control session was not rejected with the existing HTTP error contract")

            headers = {"X-Control-Session": session}
            task_id = "m25-cross-end-" + uuid.uuid4().hex[:12]
            command_id = "m25-goto-" + uuid.uuid4().hex[:12]
            command = {"command": "GOTO", "task_id": task_id, "command_id": command_id,
                       "x": args.goal_x, "y": args.goal_y}

            # Two independent HTTP clients race the same immutable command.
            async with httpx.AsyncClient(base_url=base_http, timeout=8.0) as first, \
                       httpx.AsyncClient(base_url=base_http, timeout=8.0) as second:
                responses = await asyncio.gather(
                    first.post("/api/tasks", json=command, headers=headers),
                    second.post("/api/tasks", json=command, headers=headers))
            for response in responses:
                response.raise_for_status()
            replies = [response.json() for response in responses]
            accepted = next((reply for reply in replies if not reply.get("duplicate")), None)
            duplicate = next((reply for reply in replies if reply.get("duplicate")), None)
            if accepted is None or duplicate is None or not accepted.get("ok") or not duplicate.get("ok"):
                raise RuntimeError("concurrent idempotency contract failed: " + json.dumps(replies))
            result["concurrent_submit"] = replies

            path_response = await api.get("/api/nav/path")
            path_response.raise_for_status()
            path_payload = path_response.json()
            deadline = time.monotonic() + 2.0
            while len(path_payload.get("path") or []) < 2 and time.monotonic() < deadline:
                await asyncio.sleep(.05)
                path_response = await api.get("/api/nav/path")
                path_response.raise_for_status()
                path_payload = path_response.json()
            status_response = await api.get("/api/status")
            status_response.raise_for_status()
            status = status_response.json()
            path = path_payload.get("path") or []
            map_info = status.get("map") or {}
            map_frame = (map_info.get("describe") or {}).get("name") or map_info.get("name")
            if len(path) < 2 or path[-1] != [args.goal_x, args.goal_y]:
                raise RuntimeError("planned path is absent or ends at a different goal: " +
                    json.dumps({"path": path_payload, "nav": status.get("nav"),
                                "link": status.get("link"), "accepted": accepted},
                               ensure_ascii=False))
            if map_frame != "map":
                raise RuntimeError("path map frame does not match the replay map: " +
                                   json.dumps(map_info))
            result["navigation"] = {"task_id": task_id, "command_id": command_id,
                                    "task_state": accepted.get("state"), "path_points": len(path),
                                    "path_frame": map_frame,
                                    "path": path, "candidate": (status.get("onboard") or {}).get("candidate"),
                                    "motion_output_enabled": (status.get("runtime") or {}).get(
                                        "motion_output_enabled")}

            conflict = dict(command, x=args.goal_x + .1)
            conflict_response = await api.post("/api/tasks", json=conflict, headers=headers)
            conflict_response.raise_for_status()
            conflict_result = conflict_response.json()
            result["same_id_conflict"] = conflict_result
            if conflict_result.get("conflict") is not True:
                raise RuntimeError("same command_id with different payload was not rejected")

            cancel_id = "m25-cancel-" + uuid.uuid4().hex[:12]
            await ws.send(json.dumps({"type": "task", "id": "cancel-ack",
                                      "command": "CANCEL", "task_id": task_id,
                                      "command_id": cancel_id}))
            cancel_ack = await recv_until(ws, lambda message: message.get("type") == "ack"
                                          and message.get("id") == "cancel-ack", "cancel ack")
            if cancel_ack.get("ok") is not True or cancel_ack.get("state") != "cancelled":
                raise RuntimeError("cancel ACK did not confirm cancellation: " +
                                   json.dumps(cancel_ack, ensure_ascii=False))
            result["cancel_ack"] = cancel_ack

            # Start a second task, drop the controlling WS session, and verify
            # that reconnecting does not automatically re-execute its command.
            reconnect_task_id = "m25-reconnect-" + uuid.uuid4().hex[:12]
            reconnect_command_id = "m25-reconnect-command-" + uuid.uuid4().hex[:12]
            reconnect_command = {"command": "GOTO", "task_id": reconnect_task_id,
                                 "command_id": reconnect_command_id,
                                 "x": args.goal_x, "y": args.goal_y + .2}
            start_response = await api.post("/api/tasks", json=reconnect_command, headers=headers)
            start_response.raise_for_status()
            start_result = start_response.json()
            if not start_result.get("ok"):
                raise RuntimeError("reconnect probe task was not accepted: " + json.dumps(start_result))
            await ws.close()
            await asyncio.sleep(.5)
            disconnected_tasks = (await api.get("/api/tasks")).json().get("tasks", [])
            state_after_disconnect = next((item.get("state") for item in disconnected_tasks
                                           if item.get("task_id") == reconnect_task_id), None)
            ws2, session2, _ = await open_claim(base_ws)
            heartbeat2_stop = asyncio.Event()
            heartbeat2_task = asyncio.create_task(heartbeat(ws2, heartbeat2_stop))
            try:
                reconnected_tasks = (await api.get("/api/tasks")).json().get("tasks", [])
                state_after_reconnect = next((item.get("state") for item in reconnected_tasks
                                              if item.get("task_id") == reconnect_task_id), None)
                if state_after_reconnect == "running":
                    raise RuntimeError("task resumed automatically after WebSocket reconnect")
                repeat = await api.post("/api/tasks", json=reconnect_command,
                                        headers={"X-Control-Session": session2})
                repeat.raise_for_status()
                repeat_result = repeat.json()
                if repeat_result.get("duplicate") is not True:
                    raise RuntimeError("manual same-command retry did not return the stored duplicate ACK")
                after_retry = (await api.get("/api/tasks")).json().get("tasks", [])
                state_after_manual_retry = next((item.get("state") for item in after_retry
                                                 if item.get("task_id") == reconnect_task_id), None)
                if state_after_manual_retry == "running":
                    raise RuntimeError("same-command retry reactivated the paused task")
                cleanup_id = "m25-reconnect-cancel-" + uuid.uuid4().hex[:10]
                await ws2.send(json.dumps({"type": "task", "id": "reconnect-cleanup",
                                          "command": "CANCEL", "task_id": reconnect_task_id,
                                          "command_id": cleanup_id}))
                cleanup_ack = await recv_until(ws2, lambda message: message.get("type") == "ack"
                                               and message.get("id") == "reconnect-cleanup",
                                               "reconnect probe cancel ack")
                if cleanup_ack.get("state") != "cancelled":
                    raise RuntimeError("failed to close the reconnect probe task: " +
                                       json.dumps(cleanup_ack, ensure_ascii=False))
                result["disconnect_reconnect"] = {
                    "task_state_after_disconnect": state_after_disconnect,
                    "task_state_after_reconnect_before_manual_retry": state_after_reconnect,
                    "manual_retry_ack": repeat_result,
                    "task_state_after_manual_retry": state_after_manual_retry,
                    "automatic_resubmit": False,
                    "cleanup_cancel_ack": cleanup_ack,
                }
            finally:
                heartbeat2_stop.set()
                heartbeat2_task.cancel()
                await asyncio.gather(heartbeat2_task, return_exceptions=True)
                await ws2.close()
        finally:
            heartbeat_stop.set()
            heartbeat_task.cancel()
            await asyncio.gather(heartbeat_task, return_exceptions=True)
            if not ws.close_code:
                await ws.close()

    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", default="http://127.0.0.1:8720")
    parser.add_argument("--expected-identity", default=None,
                        help="refuse task submission unless /api/health matches this value")
    parser.add_argument("--goal-x", type=float, default=1.0)
    parser.add_argument("--goal-y", type=float, default=0.0)
    parser.add_argument("--report", default=None,
                        help="write JSON evidence to a new file inside the project")
    args = parser.parse_args()
    result = asyncio.run(verify(args))
    encoded = json.dumps(result, ensure_ascii=False, indent=2) + "\n"
    if args.report:
        path = (ROOT / args.report).resolve() if not Path(args.report).is_absolute() else Path(args.report).resolve()
        if not path.is_relative_to(ROOT):
            parser.error("report path must remain inside the project folder")
        path.parent.mkdir(parents=True, exist_ok=True)
        with path.open("x", encoding="utf-8") as output:
            output.write(encoded)
        print("Wrote cross-end evidence:", path)
    else:
        print(encoded, end="")


if __name__ == "__main__":
    main()
