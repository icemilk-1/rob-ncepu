"""Continuous telemetry must not starve the command lease or buffered frames."""
import json
import threading
import time

from host_ui.tests.test_ssh_ros import connected_transport


def test_continuous_receive_yields_to_command_sends():
    transport = connected_transport()
    channel = transport.channel
    sends = []
    dispatched = []
    channel.recv_ready = lambda: True
    channel.recv = lambda size: b'{"type":"heartbeat","data":{}}\n' * 100

    def send(_):
        sends.append(time.monotonic())
        if len(sends) == 4:
            transport.closed.set()

    def dispatch(line):
        dispatched.append(json.loads(line))
        time.sleep(0.002)

    channel.on_send = send
    transport._dispatch_line = dispatch
    worker = threading.Thread(target=transport._io_loop, daemon=True)
    worker.start()
    worker.join(1)
    transport.closed.set()
    worker.join(1)
    assert not worker.is_alive()
    assert len(sends) == 4
    assert max(b - a for a, b in zip(sends, sends[1:])) < 0.25
    assert dispatched


def test_buffered_lines_are_drained_without_new_channel_bytes():
    transport = connected_transport()
    transport.RECEIVE_LINES_PER_CYCLE = 1
    transport.channel.inbox = [b'{"type":"heartbeat","data":{}}\n' * 3]
    seen = []

    def dispatch(line):
        seen.append(line)
        if len(seen) == 3:
            transport.closed.set()

    transport._dispatch_line = dispatch
    worker = threading.Thread(target=transport._io_loop, daemon=True)
    worker.start()
    worker.join(1)
    transport.closed.set()
    worker.join(1)
    assert len(seen) == 3
