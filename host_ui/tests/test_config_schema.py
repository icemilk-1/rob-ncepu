"""Check the two checked-in host profiles against the runtime configuration schema."""
import json
import math
from pathlib import Path

import pytest

from host_ui.app.config import DEFAULTS, normalize

HOST = Path(__file__).resolve().parents[1]
TRANSPORT_OPTIONS = {
    "host": "", "username": "", "source_ip": "", "known_hosts": "",
    "reconnect": DEFAULTS["link"]["reconnect"], "ssh_port": 22, "map_timeout_s": 8.0,
}


def validate(value, schema, path=""):
    if isinstance(schema, dict):
        assert isinstance(value, dict), path
        assert value.keys() == schema.keys(), path
        for key, field in schema.items():
            validate(value[key], field, f"{path}.{key}")
    elif type(schema) is float:
        assert type(value) in (int, float) and math.isfinite(value), path
    elif isinstance(schema, list):
        assert isinstance(value, list), path
        if schema and all(type(item) is str for item in schema):
            assert all(type(item) is str for item in value), path
        elif schema and all(type(item) in (int, float) for item in schema):
            # 数值列表（如 competition_report.reporter.retry_backoff_s）：
            # 之前只支持字符串列表，这里按 schema 自己的元素类型放宽。
            assert all(type(item) in (int, float) and math.isfinite(item)
                       for item in value), path
        elif not schema:
            pass
        else:
            raise AssertionError("schema 列表元素类型未覆盖: " + path)
    elif schema is None:
        assert value is None or isinstance(value, str), path
    else:
        assert type(value) is type(schema), path


@pytest.mark.parametrize("name", ["config.json", "config.example.json"])
def test_checked_in_host_config(name):
    data = json.loads((HOST / name).read_text(encoding="utf-8"))
    schema = {**DEFAULTS, "link": {**DEFAULTS["link"], "options": TRANSPORT_OPTIONS}}
    validate(data, schema)
    assert data["schema_version"] == DEFAULTS["schema_version"]
    assert data["link"]["kind"] == "ssh_ros"
    assert normalize(data)[0] == data


BODY_RADIUS_WARNING = "机身外接半径"


def test_checked_in_configs_keep_full_body_inflation():
    # 0.372 m = Lite2 0.60×0.44 m 机身外接半径 sqrt(0.30²+0.22²)；
    # config.example.json 曾为 0.3（只够纵/横轴），属安全隐患，已修正。
    for name in ("config.json", "config.example.json"):
        data = json.loads((HOST / name).read_text(encoding="utf-8"))
        assert data["nav"]["inflate_m"] >= 0.372


def test_narrow_inflation_warning_threshold():
    data, warnings = normalize({"nav": {"inflate_m": 0.3}})
    assert data["nav"]["inflate_m"] == 0.3  # 告警不改变钳制/默认值
    assert any(BODY_RADIUS_WARNING in warning for warning in warnings)
    _, warnings = normalize({"nav": {"inflate_m": 0.37}})
    assert any(BODY_RADIUS_WARNING in warning for warning in warnings)
    _, warnings = normalize({"nav": {"inflate_m": 0.372}})  # 边界值不告警
    assert not any(BODY_RADIUS_WARNING in warning for warning in warnings)
    _, warnings = normalize({})  # 默认 0.45 不告警
    assert not any(BODY_RADIUS_WARNING in warning for warning in warnings)
