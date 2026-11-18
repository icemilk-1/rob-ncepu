"""Transport failure regressions that do not open ROS or actuator channels."""
import json
import math
import threading

import pytest

from host_ui.app.transports.base import TransportCallbacks
from host_ui.app.types import GridMap
from lite2_sim.onboard import transport as module


class Peer:
    def __init__(self, chunks):
        self.chunks = iter(chunks)
        self.closed = False

    def settimeout(self, timeout):
        pass

    def recv(self, size):
        return next(self.chunks, b'')

    def close(self):
        self.closed = True


class Listener:
    def __init__(self, peers):
        self.peers = iter(peers)
        self.accepted = 0

    def accept(self):
        try:
            peer = next(self.peers)
        except StopIteration:
            raise OSError('listener closed after test connections')
        self.accepted += 1
        return peer, None


def envelope(kind, data, sequence=1):
    return dict(schema=module.IPC_SCHEMA, type=kind, data=data, sequence=sequence,
                received_monotonic_s=100.)


def state_line():
    data = dict(received=100., basic=6, position=[0., 0., 0.], rpy_deg=[0., 0., 0.])
    return (json.dumps(envelope('state', data)) + '\n').encode()


def transport(frames=None, on_map=None):
    frames = [] if frames is None else frames
    callbacks = TransportCallbacks(on_frame=frames.append, on_event=lambda *args: None, on_map=on_map)
    return module.ShadowRosTransport({}, callbacks)


@pytest.mark.parametrize('bad', [b'[]\n', b'null\n', b'"invalid"\n'])
def test_nonobject_json_cannot_kill_ingress_reconnect(monkeypatch, bad):
    monkeypatch.setattr(module.time, 'monotonic', lambda: 100.)
    frames = []
    subject = transport(frames)
    first, second = Peer([bad]), Peer([state_line()])
    subject._server = Listener([first, second])
    subject._serve()
    assert subject._server.accepted == 2
    assert len(frames) == 1
    assert first.closed and second.closed
    assert subject._connected is False
    assert subject._data == {}


def test_oversized_ingress_disconnect_allows_new_connection(monkeypatch):
    monkeypatch.setattr(module.time, 'monotonic', lambda: 100.)
    monkeypatch.setattr(module, 'MAX_LINE_BYTES', 512)
    frames = []
    subject = transport(frames)
    first, second = Peer([b'x' * 513]), Peer([state_line()])
    subject._server = Listener([first, second])
    subject._serve()
    assert subject._server.accepted == 2
    assert len(frames) == 1
    assert subject._state_stamp == 0.


@pytest.mark.parametrize('received,age,now', [
    (101., 0., 100.),
    (100., -.01, 100.),
    (100., math.nan, 100.),
    (math.inf, 0., 100.),
    (100., 0., math.nan),
])
def test_invalid_clock_ages_fail_closed(received, age, now):
    assert module.sample_age(dict(received_monotonic_s=received, age_s=age), now) == math.inf


def test_unknown_stream_cannot_grow_transport_cache(monkeypatch):
    monkeypatch.setattr(module.time, 'monotonic', lambda: 100.)
    subject = transport()
    with pytest.raises(ValueError):
        subject.ingest(envelope('unexpected_topic_name', {}))
    assert subject._data == {}


def test_map_processing_from_disconnected_session_cannot_publish(monkeypatch):
    delivered = []
    subject = transport(on_map=delivered.append)
    subject._generation = 1
    subject._pending_map = (1, dict(GridMap(2, 2, .1).to_payload(), received_monotonic_s=100.))
    entered, release = threading.Event(), threading.Event()
    original = GridMap.from_payload

    def slow_decode(payload):
        entered.set()
        assert release.wait(1.)
        return original(payload)

    monkeypatch.setattr(module.GridMap, 'from_payload', slow_decode)
    worker = threading.Thread(target=subject._map_worker, daemon=True)
    worker.start()
    assert entered.wait(1.)
    with subject._lock:
        subject._generation = 2
    release.set()
    subject._stop.set()
    worker.join(1.)
    assert not worker.is_alive()
    assert delivered == []
    assert 'map' not in subject._data
