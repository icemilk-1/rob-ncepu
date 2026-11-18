from pathlib import Path
import sys

from host_ui.app.paths import data_root, resource_root
from host_ui import run


def test_source_paths_keep_repository_root(monkeypatch):
    monkeypatch.delenv("LITE2_HOST_UI_DATA_DIR", raising=False)
    monkeypatch.setattr(sys, "frozen", False, raising=False)
    expected = Path(__file__).resolve().parents[2]
    assert resource_root() == expected
    assert data_root() == expected


def test_frozen_resources_and_data_have_separate_roots(monkeypatch, tmp_path):
    bundle = tmp_path / "bundle"
    local = tmp_path / "local"
    monkeypatch.setattr(sys, "frozen", True, raising=False)
    monkeypatch.setattr(sys, "_MEIPASS", str(bundle), raising=False)
    monkeypatch.setenv("LOCALAPPDATA", str(local))
    monkeypatch.delenv("LITE2_HOST_UI_DATA_DIR", raising=False)
    assert resource_root() == bundle.resolve()
    assert data_root() == (local / "Lite2HostUI").resolve()


def test_explicit_data_root_preserves_bundled_resource_path(monkeypatch, tmp_path):
    bundle, data = tmp_path / "bundle", tmp_path / "data"
    monkeypatch.setattr(sys, "frozen", True, raising=False)
    monkeypatch.setattr(sys, "_MEIPASS", str(bundle), raising=False)
    monkeypatch.setenv("LITE2_HOST_UI_DATA_DIR", str(data))
    assert resource_root() == bundle.resolve()
    assert data_root() == data.resolve()


def test_web_uses_desktop_config_before_repository_config(monkeypatch, tmp_path):
    local = tmp_path / "local"
    repo = tmp_path / "repo"
    override = tmp_path / "override"
    monkeypatch.setenv("LOCALAPPDATA", str(local))
    monkeypatch.delenv("LITE2_HOST_UI_DATA_DIR", raising=False)

    def create_config(root):
        path = root / "host_ui" / "config.json"
        path.parent.mkdir(parents=True)
        path.write_text("{}", encoding="utf-8")
        return path

    assert run.default_config_path(repo) is None
    source = create_config(repo)
    assert run.default_config_path(repo) == source
    shared = create_config(local / "Lite2HostUI")
    assert run.default_config_path(repo) == shared
    monkeypatch.setenv("LITE2_HOST_UI_DATA_DIR", f" {override} ")
    assert run.default_config_path(repo) == source
    overridden = create_config(override)
    assert run.default_config_path(repo) == overridden


def test_explicit_web_config_bypasses_desktop_config(monkeypatch, tmp_path):
    custom = tmp_path / "custom.json"
    custom.write_text('{"web": {"port": 9876}}', encoding="utf-8")

    def unexpected_lookup(repo_root):
        raise AssertionError("An explicit config bypasses default lookup")

    monkeypatch.setattr(run, "default_config_path", unexpected_lookup)
    monkeypatch.setattr(run, "create_app", lambda config, auto_connect: config)
    observed = {}
    monkeypatch.setattr(run.uvicorn, "run", lambda app, **kw: observed.update(config=app, **kw))

    assert run.main(["--config", str(custom), "--no-open", "--no-connect"]) == 0
    assert observed["config"].path == custom
    assert observed["port"] == 9876
