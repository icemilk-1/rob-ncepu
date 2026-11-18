"""Source fingerprint used to refuse stale desktop backend reuse."""
import json
from io import BytesIO

from host_ui.app.build_identity import IDENTITY_FILES, source_fingerprint
from host_ui.desktop import Backend


def test_source_fingerprint_is_stable_and_tracks_file_bytes(tmp_path):
    root = tmp_path / "tree"
    for relative in IDENTITY_FILES:
        path = root / relative
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(f"payload:{relative}\n", encoding="utf-8")
    first = source_fingerprint(root)
    second = source_fingerprint(root)
    assert first == second
    assert len(first) == 32
    target = root / "host_ui/web/workspace.js"
    target.write_text(target.read_text(encoding="utf-8") + "changed\n", encoding="utf-8")
    assert source_fingerprint(root) != first


def test_attach_existing_requires_matching_build_identity(monkeypatch):
    from host_ui.app import build_identity as identity_module
    from host_ui.app.node import HOST_UI_VERSION

    local = "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa"
    remote = "bbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbb"
    monkeypatch.setattr(identity_module, "source_fingerprint", lambda: local)
    # desktop imports source_fingerprint inside the method; patch the module it uses.
    monkeypatch.setattr("host_ui.app.build_identity.source_fingerprint", lambda: local)

    class Response(BytesIO):
        def __enter__(self):
            return self

        def __exit__(self, *args):
            return False

    def fake_urlopen(url, timeout=2):
        if url.endswith("/api/status"):
            payload = {
                "version": HOST_UI_VERSION,
                "build_identity": remote,
                "safety": {},
                "operator": {},
            }
        else:
            payload = {"kinds": ["ssh_ros"]}
        return Response(json.dumps(payload).encode("utf-8"))

    monkeypatch.setattr("host_ui.desktop.urlopen", fake_urlopen)
    backend = Backend(config=object(), port=8710)
    assert backend._attach_existing() is False
    assert backend._stale_backend is True

    def matching_urlopen(url, timeout=2):
        if url.endswith("/api/status"):
            payload = {
                "version": HOST_UI_VERSION,
                "build_identity": local,
                "safety": {},
                "operator": {},
            }
        else:
            payload = {"kinds": ["ssh_ros"]}
        return Response(json.dumps(payload).encode("utf-8"))

    monkeypatch.setattr("host_ui.desktop.urlopen", matching_urlopen)
    assert backend._attach_existing() is True
    assert backend.external is True
    assert backend._stale_backend is False


def test_start_refuses_stale_backend_with_clear_message(monkeypatch):
    backend = Backend(config=object(), port=8710)

    class FakeSocket:
        def setsockopt(self, *args):
            return None

        def bind(self, *args):
            raise OSError(10048, "address in use")

        def close(self):
            return None

    def refuse_attach():
        backend._stale_backend = True
        return False

    monkeypatch.setattr("host_ui.desktop.socket.socket", lambda *a, **k: FakeSocket())
    monkeypatch.setattr(backend, "_attach_existing", refuse_attach)
    try:
        backend.start()
        assert False, "expected RuntimeError"
    except RuntimeError as error:
        assert "源码与当前程序不一致" in str(error)
