from fastapi.testclient import TestClient

from host_ui.app.config import Config
from host_ui.app.server import create_app


def test_metrics_require_the_api_token_and_report_link_state():
    app = create_app(Config({"web": {"token": "metrics-test"}}), auto_connect=False)
    with TestClient(app) as client:
        assert client.get("/api/metrics").status_code == 403
        response = client.get("/api/metrics", headers={"X-Auth-Token": "metrics-test"})
    assert response.status_code == 200
    assert "version=0.0.4" in response.headers["content-type"]
    assert "airace_link_connected 0" in response.text
    assert "airace_uptime_seconds " in response.text
