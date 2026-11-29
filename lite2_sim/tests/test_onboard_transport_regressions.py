"""Transport failure regressions that do not open ROS or actuator channels."""
import json
import math
import os
import queue
import socket
import threading
import time

import pytest

from host_ui.app.transports.base import TransportCallbacks
from host_ui.app.types import GridMap
import lite2_sim.hardware.onboard_ros_ingress as ingress_module
from lite2_sim.hardware.onboard_ros_ingress import RosIngress
from lite2_sim.onboard import transport as module


class Peer:
    def __init__(self, chunks):
        self.chunks = iter(chunks)
        self.closed = False

    def settimeout(self, timeout):
        pass

    def recv(self, size):
        return next(self.chunks, b'')

    def sendall(self, data):
        pass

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


def test_coalesced_valid_frames_never_trip_the_line_cap(monkeypatch):
    """Batch size is not frame size: several valid frames in one recv batch
    must be drained one by one, not treated as a single oversized message."""
    monkeypatch.setattr(module.time, 'monotonic', lambda: 100.)
    monkeypatch.setattr(module, 'MAX_LINE_BYTES', 512)

    def line(sequence):
        data = dict(received=100., basic=6, position=[0., 0., 0.], rpy_deg=[0., 0., 0.])
        return (json.dumps(dict(envelope('state', data, sequence), received_monotonic_s=100.))
                + '\n').encode()

    batch = b''.join(line(sequence) for sequence in range(1, 21))
    assert len(batch) > 512
    frames = []
    subject = transport(frames)
    first, second = Peer([batch]), Peer([line(21)])
    subject._server = Listener([first, second])
    subject._serve()
    assert subject._server.accepted == 2
    assert len(frames) == 21
    assert subject.input_error == ''


def test_oversized_complete_line_still_disconnects(monkeypatch):
    monkeypatch.setattr(module.time, 'monotonic', lambda: 100.)
    monkeypatch.setattr(module, 'MAX_LINE_BYTES', 512)
    frames = []
    subject = transport(frames)
    first, second = Peer([b'x' * 513 + b'\n']), Peer([state_line()])
    subject._server = Listener([first, second])
    subject._serve()
    assert subject._server.accepted == 2
    # Only the second connection's frame survives: the oversized line closed
    # the first one before any frame was ingested.
    assert len(frames) == 1


class Channel:
    def __init__(self, chunks):
        self.chunks = iter(chunks)

    def recv(self, size):
        return next(self.chunks, b'')


def candidate_line(sequence, padding=0):
    data = dict(linear_m_s=0., angular_rad_s=0., created_monotonic_s=10.,
                valid_until_monotonic_s=10.2, shadow=True, motion_output_enabled=False,
                padding='x' * padding)
    return (json.dumps(dict(envelope('candidate', data, sequence), received_monotonic_s=10.))
            + '\n').encode()


def ingress_reader():
    node = RosIngress.__new__(RosIngress)
    node.stop = threading.Event()
    node.lock = threading.RLock()
    node.stats = {'candidates': 0, 'candidate_rejections': 0}
    node.candidate = {}
    node.candidate_stopped = True
    published = []
    node.publish_candidate = published.append
    return node, published


def test_coalesced_candidates_share_a_batch_without_disconnect(monkeypatch):
    """Field 2026-11-28: the ingress counted a whole recv batch against the
    128 KiB frame cap, closed the link and the UI cycled stale_state/map_invalid."""
    monkeypatch.setattr(ingress_module, 'monotonic', lambda: 10.1)
    monkeypatch.setattr(ingress_module, 'MAX_CANDIDATE_BYTES', 64 * 1024)
    node, published = ingress_reader()
    frames = b''.join(candidate_line(sequence, 56 * 1024) for sequence in (1, 2, 3))
    assert len(frames) > 2 * 64 * 1024
    chunks = [frames[start:start + 65536] for start in range(0, len(frames), 65536)]
    reader_stop = threading.Event()
    node.read_candidates(Channel(chunks), reader_stop, {})
    # The reader may end when the fake channel closes; the regression signal is
    # that every coalesced frame was validated instead of one oversized error.
    assert node.stats['candidates'] == 3
    assert node.stats['candidate_rejections'] == 0
    assert len(published) == 3


def test_single_oversized_candidate_frame_still_closes_reader(monkeypatch):
    monkeypatch.setattr(ingress_module, 'monotonic', lambda: 10.1)
    monkeypatch.setattr(ingress_module, 'MAX_CANDIDATE_BYTES', 64 * 1024)
    node, published = ingress_reader()
    frame = candidate_line(1, 70 * 1024)
    reader_stop = threading.Event()
    node.read_candidates(Channel([frame]), reader_stop, {})
    # The per-frame cap still rejects the whole frame instead of ingesting it.
    assert node.stats['candidates'] == 0
    assert published == []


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
    subject._pending_map = (1, dict(GridMap(2, 2, .1).to_payload(), received_monotonic_s=100.), None)
    entered, release = threading.Event(), threading.Event()
    original = GridMap.from_payload

    def slow_decode(payload, **kwargs):
        entered.set()
        assert release.wait(1.)
        return original(payload, **kwargs)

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


@pytest.mark.skipif(not hasattr(os, 'posix_fallocate') or not hasattr(socket, 'AF_UNIX'),
                    reason='requires Unix shared memory and sockets')
def test_mmap_negotiation_preserves_legacy_frames_and_skips_overwritten_maps(tmp_path, monkeypatch):
    monkeypatch.setattr(module.map_ipc, 'DIRECTORY', str(tmp_path))
    delivered = queue.Queue()
    subject = transport(on_map=delivered.put)
    subject.socket_path = str(tmp_path / 'ingress.sock')

    def make_frame(sequence, raw):
        grid = GridMap(2, 2, .1, data=raw)
        payload = dict(grid.to_payload(), data=raw, source_stamp_s=sequence,
                       age_s=.01, map_identity='test-map', content_revision=sequence)
        return dict(envelope('map', payload, sequence), received_monotonic_s=time.monotonic())

    subject.start()
    try:
        with socket.socket(socket.AF_UNIX) as peer:
            peer.settimeout(2.)
            peer.connect(subject.socket_path)
            with peer.makefile('rb') as stream:
                hello = json.loads(stream.readline())
            assert hello['type'] == module.map_ipc.CAPABILITY

            legacy = make_frame(1, bytes([255, 0, 49, 100]))
            RosIngress.encode_map_frame(legacy, None)
            peer.sendall((json.dumps(legacy) + '\n').encode())
            assert bytes(delivered.get(timeout=2.).data) == bytes([255, 0, 49, 100])

            writer = module.map_ipc.GridBuffer.open_writer(hello['data'])
            try:
                overwritten = make_frame(2, bytes([0, 0, 49, 100]))
                latest = make_frame(3, bytes([49, 0, 49, 100]))
                RosIngress.encode_map_frame(overwritten, writer)
                RosIngress.encode_map_frame(latest, writer)
                assert 'data' not in latest['data'] and latest['data']['shared_map_bytes'] == 4
                peer.sendall((json.dumps(overwritten) + '\n' + json.dumps(latest) + '\n').encode())
                received = delivered.get(timeout=2.)
                assert bytes(received.data) == bytes([49, 0, 49, 100])
                assert received.content_revision == received.source_stamp == 3
                assert received.map_identity == 'test-map'
                assert not (tmp_path / hello['data']).exists()
            finally:
                writer.close()
    finally:
        subject.stop()
