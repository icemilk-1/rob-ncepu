"""本机 SSH 凭据注入接口。"""
from __future__ import annotations

import os

import pytest
from fastapi.testclient import TestClient

from host_ui.app.config import Config
from host_ui.app import server as server_mod
from host_ui.app.server import create_app


def make_client() -> TestClient:
    config = Config({"web": {"host": "127.0.0.1", "port": 8710},
                     "link": {"kind": "mock"}, "record": {"enabled": False}})
    return TestClient(create_app(config, auto_connect=False))


def test_credentials_ssh_sets_and_clears_env(monkeypatch):
    monkeypatch.delenv("HOST_UI_SSH_PASSWORD", raising=False)
    client = make_client()
    with client:
        set_result = client.post("/api/credentials/ssh", json={"password": "secret-value"})
        assert set_result.status_code == 200
        assert set_result.json()["ok"] is True
        assert os.environ["HOST_UI_SSH_PASSWORD"] == "secret-value"

        clear_result = client.post("/api/credentials/ssh", json={"password": ""})
        assert clear_result.status_code == 200
        assert clear_result.json()["ok"] is True
        assert "HOST_UI_SSH_PASSWORD" not in os.environ


def test_credentials_ssh_rejects_oversized_password():
    client = make_client()
    with client:
        result = client.post("/api/credentials/ssh", json={"password": "x" * 1025})
        assert result.status_code == 200
        body = result.json()
        assert body["ok"] is False
        assert "长度" in body["message"]


def test_credentials_ssh_rejects_non_loopback(monkeypatch):
    client = make_client()
    monkeypatch.setattr(server_mod, "_is_loopback", lambda host: False)
    with client:
        result = client.post("/api/credentials/ssh", json={"password": "x"})
        assert result.status_code == 403
        assert result.json()["ok"] is False


def test_credentials_ssh_skips_session_binding():
    """桌面复用服务时没有浏览器会话令牌，仍应能写入密码。"""
    client = make_client()
    with client:
        with client.websocket_connect(
                "/ws", headers={"origin": "http://127.0.0.1:8710"}) as ws:
            hello = ws.receive_json()
            assert hello["type"] == "hello"
            assert hello["data"]["client_session"]
            result = client.post("/api/credentials/ssh", json={"password": "from-desktop"})
            assert result.status_code == 200
            assert result.json()["ok"] is True
            assert os.environ["HOST_UI_SSH_PASSWORD"] == "from-desktop"


def test_link_success_persists_config(tmp_path):
    config_path = tmp_path / "config.json"
    config = Config({"web": {"host": "127.0.0.1", "port": 8710},
                     "link": {"kind": "mock"}, "record": {"enabled": False}})
    config.path = config_path
    config.save()
    client = TestClient(create_app(config, auto_connect=False))
    with client:
        result = client.post("/api/link", json={"kind": "mock", "options": {}})
        assert result.status_code == 200
        assert result.json()["ok"] is True
        saved = Config.load(config_path)
        assert saved.get("link.kind") == "mock"
