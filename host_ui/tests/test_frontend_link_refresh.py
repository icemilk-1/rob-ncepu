from pathlib import Path

from fastapi.testclient import TestClient

from host_ui.app.build_identity import source_fingerprint
from host_ui.app.config import Config
from host_ui.app.server import create_app


def test_header_has_safe_persistent_link_refresh_control():
    root = Path(__file__).resolve().parents[1]
    html = (root / "web/index.html").read_text(encoding="utf-8")
    script = (root / "web/app.js").read_text(encoding="utf-8")

    assert 'id="btn-link-refresh"' in html
    assert 'id="link-refresh-label"' in html
    assert '$("btn-link-refresh").addEventListener("click", reconnectCurrentLink)' in script
    assert 'fetchJson("/api/link", { kind, options })' in script
    assert "button.disabled = true" in script
    assert "button.disabled = false" in script


def test_frontend_assets_and_shell_disable_stale_browser_cache():
    config = Config({"link": {"kind": "mock"}, "map": {"demo": True}})
    with TestClient(create_app(config, auto_connect=False)) as client:
        index = client.get("/")
        assert index.status_code == 200
        assert "no-store" in index.headers["cache-control"]
        fingerprint = source_fingerprint()
        for name in ("style.css", "workspace.css", "map.js", "app.js", "workspace.js"):
            url = f"/static/{name}?v={fingerprint}"
            assert url in index.text
            for method in ("GET", "HEAD"):
                response = client.request(method, url)
                assert response.status_code == 200
                assert "no-store" in response.headers["cache-control"]
