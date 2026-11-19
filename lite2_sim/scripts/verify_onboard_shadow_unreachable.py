#!/usr/bin/env python3
"""Submit one Shadow GOTO and verify the real planner rejects a blocked map."""
import argparse
import asyncio
import json
from pathlib import Path
import time
import uuid

import httpx
import websockets


ROOT = Path(__file__).resolve().parents[2]


async def verify(args):
    http_url = args.url.rstrip("/")
    ws_url = http_url.replace("https://", "wss://", 1).replace("http://", "ws://", 1) + "/ws"
    async with httpx.AsyncClient(base_url=http_url, timeout=5.0) as api:
        health = (await api.get("/api/health")).json()
        expected = args.expected_identity or health.get("build_identity")
        if not expected or health.get("build_identity") != expected:
            raise RuntimeError("build_identity mismatch; refusing to submit task")
        if (health.get("runtime") or {}).get("motion_output_enabled") is not False:
            raise RuntimeError("refusing a Runtime that is not Shadow-only")
        status = (await api.get("/api/status")).json()
        map_identity = ((status.get("map") or {}).get("describe") or {}).get("map_identity")
        if map_identity != "m25-shadow-blocked":
            raise RuntimeError("blocked replay map is not active: " + str(map_identity))

        ws = await websockets.connect(ws_url, open_timeout=8, close_timeout=2)
        try:
            hello = json.loads(await ws.recv())
            if hello.get("type") != "hello":
                raise RuntimeError("missing WebSocket hello")
            session = (hello.get("data") or {}).get("client_session")
            claim_id = "blocked-claim-" + uuid.uuid4().hex[:8]
            await ws.send(json.dumps({"type": "claim_control", "id": claim_id}))
            while True:
                reply = json.loads(await ws.recv())
                if reply.get("id") == claim_id:
                    if reply.get("ok") is not True:
                        raise RuntimeError("control claim rejected")
                    break

            async def send_heartbeat():
                while True:
                    await ws.send(json.dumps({"type": "heartbeat", "t": time.time()}))
                    await asyncio.sleep(.2)

            heartbeat = asyncio.create_task(send_heartbeat())
            try:
                task_id = "m25-unreachable-" + uuid.uuid4().hex[:10]
                command_id = "m25-unreachable-command-" + uuid.uuid4().hex[:10]
                response = await api.post("/api/tasks", headers={"X-Control-Session": session},
                    json={"command": "GOTO", "task_id": task_id, "command_id": command_id,
                          "x": args.goal_x, "y": args.goal_y})
                response.raise_for_status()
                ack = response.json()
                path = (await api.get("/api/nav/path")).json().get("path") or []
                current = (await api.get("/api/status")).json()
                task = next(item for item in (await api.get("/api/tasks")).json()["tasks"]
                            if item["task_id"] == task_id)
                result = {"build_identity": health.get("build_identity"), "task_id": task_id,
                          "command_id": command_id, "ack": ack, "task_state": task["state"],
                          "path": path, "path_frame": "map",
                          "candidate": (current.get("onboard") or {}).get("candidate"),
                          "motion_output_enabled": (current.get("runtime") or {}).get(
                              "motion_output_enabled"), "map_identity": map_identity}
                if ack.get("ok") is not False or ack.get("state") != "failed" or path:
                    raise RuntimeError("unreachable target was not rejected: " +
                                       json.dumps(result, ensure_ascii=False))
                return result
            finally:
                heartbeat.cancel()
                await asyncio.gather(heartbeat, return_exceptions=True)
        finally:
            await ws.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", default="http://127.0.0.1:8720")
    parser.add_argument("--expected-identity", default=None)
    parser.add_argument("--goal-x", type=float, default=1.0)
    parser.add_argument("--goal-y", type=float, default=0.0)
    parser.add_argument("--report", default=None)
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
        print("Wrote unreachable-target evidence:", path)
    else:
        print(encoded, end="")


if __name__ == "__main__":
    main()
