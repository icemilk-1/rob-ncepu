import json
import os
import sys
from types import SimpleNamespace
from urllib.error import HTTPError
from io import BytesIO

import pytest

if sys.platform != "win32":
    pytest.skip("Windows Credential Manager integration", allow_module_level=True)

import pywintypes

from host_ui.desktop import (
    DesktopApi, _seed_desktop_link, maybe_auto_connect, DEFAULT_SSH_HOST, DEFAULT_SSH_USER,
)


def missing(*args):
    raise pywintypes.error(1168, "CredRead", "Not found")


def test_first_launch_with_no_saved_password(monkeypatch):
    monkeypatch.setitem(sys.modules, "win32cred", SimpleNamespace(
        CredRead=missing, CRED_TYPE_GENERIC=1))
    assert DesktopApi().restore_password("robot", "user") is False


def test_session_only_password_with_no_previous_saved_credential(monkeypatch):
    monkeypatch.setitem(sys.modules, "win32cred", SimpleNamespace(
        CredDelete=missing, CRED_TYPE_GENERIC=1))
    monkeypatch.delenv("HOST_UI_SSH_PASSWORD", raising=False)
    result = DesktopApi().set_ssh_password("temporary", False, "robot", "user")
    assert result["ok"]
    assert os.environ["HOST_UI_SSH_PASSWORD"] == "temporary"


def test_switching_account_discards_previous_password(monkeypatch):
    monkeypatch.setitem(sys.modules, "win32cred", SimpleNamespace(
        CredRead=missing, CRED_TYPE_GENERIC=1))
    monkeypatch.setenv("HOST_UI_SSH_PASSWORD", "previous")
    api = DesktopApi()
    api.restore_password("old", "user")
    assert api.set_ssh_password("", False, "new", "user")["ok"]
    assert "HOST_UI_SSH_PASSWORD" not in os.environ


def test_seed_desktop_link_upgrades_empty_mock():
    config = SimpleNamespace(data={"link": {"kind": "mock", "options": {}}})

    def get(key, default=None):
        parts = key.split(".")
        cursor = config.data
        for part in parts:
            if not isinstance(cursor, dict) or part not in cursor:
                return default
            cursor = cursor[part]
        return cursor

    def update(patch):
        config.data["link"] = patch["link"]

    config.get = get
    config.update = update
    assert _seed_desktop_link(config) is True
    assert config.data["link"]["kind"] == "ssh_ros"
    assert config.data["link"]["options"]["host"] == DEFAULT_SSH_HOST
    assert config.data["link"]["options"]["username"] == DEFAULT_SSH_USER


def test_seed_desktop_link_keeps_explicit_mock_options():
    config = SimpleNamespace(data={"link": {"kind": "mock", "options": {"start_x": 1}}})

    def get(key, default=None):
        parts = key.split(".")
        cursor = config.data
        for part in parts:
            if not isinstance(cursor, dict) or part not in cursor:
                return default
            cursor = cursor[part]
        return cursor

    config.get = get
    config.update = lambda patch: None
    assert _seed_desktop_link(config) is False


def test_external_set_password_syncs_via_api(monkeypatch):
    monkeypatch.setitem(sys.modules, "win32cred", SimpleNamespace(
        CredDelete=missing, CredWrite=lambda *a, **k: None,
        CRED_TYPE_GENERIC=1, CRED_PERSIST_LOCAL_MACHINE=2))
    posts = []

    def fake_post(url, payload, timeout=5):
        posts.append((url, payload))
        return {"ok": True, "message": "SSH 密码已写入服务进程"}

    monkeypatch.setattr("host_ui.desktop._post_json", fake_post)
    api = DesktopApi()
    api._backend = SimpleNamespace(port=8710, external=True)
    result = api.set_ssh_password("robot-secret", True, DEFAULT_SSH_HOST, DEFAULT_SSH_USER)
    assert result["ok"]
    assert os.environ["HOST_UI_SSH_PASSWORD"] == "robot-secret"
    assert posts == [("http://127.0.0.1:8710/api/credentials/ssh",
                      {"password": "robot-secret"})]


def test_maybe_auto_connect_posts_ssh_ros(monkeypatch):
    monkeypatch.setenv("HOST_UI_SSH_PASSWORD", "secret")
    posts = []

    def fake_post(url, payload, timeout=5):
        posts.append((url, payload, timeout))
        return {"ok": True, "message": "connected"}

    monkeypatch.setattr("host_ui.desktop._post_json", fake_post)
    backend = SimpleNamespace(
        port=8710,
        config=SimpleNamespace(get=lambda key, default=None: {
            "link.kind": "ssh_ros",
            "link.options": {"host": DEFAULT_SSH_HOST, "username": DEFAULT_SSH_USER},
        }.get(key, default)),
    )
    api = DesktopApi()
    api._backend = backend
    maybe_auto_connect(backend, api)
    assert posts[0][0].endswith("/api/credentials/ssh")
    assert posts[1][0].endswith("/api/link")
    assert posts[1][1]["kind"] == "ssh_ros"


def test_maybe_auto_connect_skips_without_password(monkeypatch):
    monkeypatch.delenv("HOST_UI_SSH_PASSWORD", raising=False)
    posts = []
    monkeypatch.setattr("host_ui.desktop._post_json",
                        lambda *a, **k: posts.append(a) or {"ok": True})
    backend = SimpleNamespace(
        port=8710,
        config=SimpleNamespace(get=lambda key, default=None: "ssh_ros" if key == "link.kind" else {}),
    )
    maybe_auto_connect(backend, DesktopApi())
    assert posts == []
