"""Verify that the task terminal cannot create a Windows navigation backend."""
import json
from io import BytesIO
from pathlib import Path
import shutil
import subprocess
from types import SimpleNamespace

import pytest
from fastapi.testclient import TestClient

from host_ui import desktop
from host_ui.app.config import Config
from host_ui.app.node import HostNode
from host_ui.app.server import create_app, dispatch_client_message


class TaskNode(HostNode):
    runtime_location = "onboard"
    motion_output_enabled = False

    def submit_task(self, payload):
        return {"ok": True, "task_id": payload["task_id"],
                "command_id": payload["command_id"], "state": "accepted"}

    def task_snapshot(self):
        return {"task_id": "task-1", "state": "paused"}


def test_task_api_uses_factory_and_preserves_retry_identifiers():
    config = Config({"safety": {"require_operator": False}, "map": {"demo": False}})
    with TestClient(create_app(config, auto_connect=False, node_factory=TaskNode)) as client:
        assert isinstance(client.app.state.node, TaskNode)
        health = client.get("/api/health").json()
        assert health["runtime"] == {"location": "onboard", "motion_output_enabled": False}
        command = {"task_id": "mission-a", "command_id": "request-a", "command": "START"}
        response = client.post("/api/tasks", json=command).json()
        assert response["task_id"] == "mission-a"
        assert response["command_id"] == "request-a"
        assert client.get("/api/tasks").json()["state"] == "paused"


def test_task_api_requires_operator_before_submission():
    config = Config({"map": {"demo": False}})
    with TestClient(create_app(config, auto_connect=False, node_factory=TaskNode)) as client:
        response = client.post("/api/tasks", json={"command": "START"}).json()
        assert response["ok"] is False
        assert "操控权" in response["message"]


def test_websocket_task_message_uses_same_operator_gate():
    node = TaskNode(Config({"map": {"demo": False}}))
    payload = {"type": "task", "task_id": "mission-a", "command_id": "request-a", "command": "START"}
    assert dispatch_client_message(node, payload, client_id=7)["ok"] is False
    node.set_operator(7)
    assert dispatch_client_message(node, payload, client_id=7)["command_id"] == "request-a"
    node.shutdown()


def test_terminal_validates_onboard_service_and_sends_token_as_header(monkeypatch):
    calls = []

    def urlopen(request, timeout):
        calls.append((request.full_url, request.get_header("X-auth-token")))
        return BytesIO(json.dumps({"runtime": {"location": "onboard"}}).encode())

    monkeypatch.setattr(desktop, "urlopen", urlopen)
    backend = desktop.TerminalBackend("http://127.0.0.1:8720/?token=test-token")
    backend.start()
    assert calls == [("http://127.0.0.1:8720/api/health", "test-token")]
    assert backend.url == "http://127.0.0.1:8720/?token=test-token"
    monkeypatch.setattr(desktop, "urlopen", lambda *a, **k: BytesIO(b'{"runtime":{"location":"host"}}'))
    with pytest.raises(RuntimeError, match="机载运行位置"):
        backend.start()


def test_terminal_main_never_constructs_local_backend_or_loads_robot_credentials(monkeypatch, tmp_path):
    monkeypatch.setattr(desktop, "configure_storage", lambda *args, **kwargs: tmp_path)

    def forbidden(*args, **kwargs):
        pytest.fail("Terminal attempted to construct the Windows control backend")

    monkeypatch.setattr(desktop, "Backend", forbidden)
    monkeypatch.setattr(desktop, "load_config", forbidden)
    monkeypatch.setattr(desktop, "DesktopApi", forbidden)
    monkeypatch.setattr(desktop.TerminalBackend, "get_json", lambda self, path:
                        {"runtime": {"location": "onboard"}} if path.endswith("health") else {"state": "paused"})
    report = tmp_path / "report.json"
    assert desktop.main(["--backend-url", "http://127.0.0.1:8720", "--self-check",
                         "--report", str(report)]) == 0
    assert json.loads(report.read_text())["windows_navigation_process"] is False


@pytest.mark.parametrize("url", ["file:///tmp/index.html", "http://user:password@robot",
                                  "http://robot/other", "http://robot/?extra=1"])
def test_terminal_rejects_ambiguous_backend_addresses(url):
    with pytest.raises(ValueError):
        desktop.TerminalBackend(url)


def test_frontend_reuses_ids_after_lost_response_and_serializes_task_requests():
    node = shutil.which("node")
    if node is None:
        pytest.skip("Node.js is required for frontend task identity checks")
    script = Path(__file__).with_name("onboard_terminal_frontend.cjs")
    result = subprocess.run([node, str(script)], capture_output=True, text=True, timeout=15)
    assert result.returncode == 0, result.stdout + result.stderr


def test_launcher_reuses_existing_onboard_forward_without_reading_credentials(monkeypatch):
    from host_ui.onboard_terminal import OnboardForward

    monkeypatch.setattr(desktop.TerminalBackend, "start", lambda self: None)
    forward = OnboardForward()
    forward.start()
    assert forward.reused is True
    assert forward.client is None
    assert forward.server is None
    forward.stop()
