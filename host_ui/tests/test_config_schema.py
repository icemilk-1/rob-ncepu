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
        assert isinstance(value, list) and all(type(item) is str for item in value), path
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


def test_checked_in_configs_share_the_sanctioned_inflation():
    # 0.372 m = Lite2 0.60×0.44 m 机身外接半径 sqrt(0.30²+0.22²)。
    # 2026-11-29 操作员决定：随仓库发布的两份配置统一取窄通道档 0.30 m，即**接受**
    # 车角不被膨胀覆盖，由 normalize() 的持续告警（见下一条测试）承担提示责任。
    # 因此这里守的是"两份配置不得各自漂移"，不再要求 inflate ≥ 外接半径。
    for name in ("config.json", "config.example.json"):
        data = json.loads((HOST / name).read_text(encoding="utf-8"))
        assert data["nav"]["inflate_m"] == 0.30


def test_narrow_inflation_warning_threshold():
    data, warnings = normalize({"nav": {"inflate_m": 0.3}})
    assert data["nav"]["inflate_m"] == 0.3  # 告警不改变钳制/默认值
    assert any(BODY_RADIUS_WARNING in warning for warning in warnings)
    _, warnings = normalize({"nav": {"inflate_m": 0.37}})
    assert any(BODY_RADIUS_WARNING in warning for warning in warnings)
    _, warnings = normalize({"nav": {"inflate_m": 0.372}})  # 边界值不告警
    assert not any(BODY_RADIUS_WARNING in warning for warning in warnings)
    _, warnings = normalize({})  # 2026-11-29 起默认档 0.30，低于外接半径 → 必告警
    assert any(BODY_RADIUS_WARNING in warning for warning in warnings)
