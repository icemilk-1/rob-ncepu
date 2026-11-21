"""LAN exposure knobs for the onboard HTTP/WS entry.

Defaults must stay safe: loopback bind, no anonymous network access, and a hard
refusal to serve a non-loopback bind without a token.
"""
import pytest

from lite2_sim.onboard.__main__ import _web_env_overrides


def test_defaults_are_loopback_and_closed(monkeypatch):
    for name in ("LITE2_WEB_HOST", "LITE2_WEB_TOKEN", "LITE2_WEB_ALLOWED_ORIGINS",
                 "LITE2_WEB_ALLOW_UNAUTH"):
        monkeypatch.delenv(name, raising=False)
    assert _web_env_overrides(8720) == {
        "host": "127.0.0.1",
        "port": 8720,
        "allow_unauthenticated_network": False,
    }


def test_token_and_origin_allow_list(monkeypatch):
    monkeypatch.setenv("LITE2_WEB_HOST", "0.0.0.0")
    monkeypatch.setenv("LITE2_WEB_TOKEN", "secret-token")
    monkeypatch.setenv(
        "LITE2_WEB_ALLOWED_ORIGINS",
        "http://192.168.1.103:8720, http://127.0.0.1:8720")
    overrides = _web_env_overrides(8720)
    assert overrides["host"] == "0.0.0.0"
    assert overrides["token"] == "secret-token"
    assert overrides["allowed_origins"] == [
        "http://192.168.1.103:8720", "http://127.0.0.1:8720"]


def test_non_loopback_without_token_is_rejected():
    from host_ui.app.config import Config
    from host_ui.app.server import create_app

    config = Config()
    config.update({"web": {"host": "0.0.0.0", "port": 8720, "token": "",
                           "allow_unauthenticated_network": False}})
    with pytest.raises(RuntimeError):
        create_app(config, node_factory=lambda cfg: None)