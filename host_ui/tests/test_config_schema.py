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
