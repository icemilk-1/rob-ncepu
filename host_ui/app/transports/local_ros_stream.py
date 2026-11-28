"""Run the legacy ROS1 stream on the same Xavier as the navigation process."""
from __future__ import annotations

import os
import select
import socket
import subprocess

from ..paths import resource_root
from .base import TransportError
from .ssh_ros import SshRosTransport, overlay_source_snippet


class _LocalStreamChannel:
    """The subset of the SSH channel used by the shared JSON stream loop."""

    def __init__(self, command):
        parent, child = socket.socketpair()
        try:
            self.process = subprocess.Popen(command, stdin=child, stdout=child, stderr=subprocess.PIPE)
        except Exception:
            parent.close()
            raise
        finally:
            child.close()
        self.socket = parent
        self.socket.settimeout(0.3)

    def exit_status_ready(self):
        return self.process.poll() is not None

    def recv_ready(self):
        return bool(select.select([self.socket], [], [], 0)[0])

    def recv(self, size):
        return self.socket.recv(size)

    def recv_stderr_ready(self):
        return bool(select.select([self.process.stderr], [], [], 0)[0])

    def recv_stderr(self, size):
        return os.read(self.process.stderr.fileno(), size)

    def sendall(self, data):
        self.socket.sendall(data)

    def close(self):
        self.socket.close()
        try:
            self.process.wait(timeout=1)
        except subprocess.TimeoutExpired:
            self.process.terminate()
            try:
                self.process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()
        finally:
            self.process.stderr.close()


class LocalRosStreamTransport(SshRosTransport):
    """Preserve the legacy ROS stream, watchdog and bridge control protocol."""

    label = "Xavier 本机 ROS · 旧版控制链"

    def _connect(self):
        if os.name != "posix":
            raise TransportError("本机 ROS 数据流需要 Xavier Linux")
        script = resource_root() / "host_ui/app/transports/ssh_ros_stream.py"
        command = [
            "/bin/bash", "-c",
            'source /opt/ros/melodic/setup.bash && '
            'source "$HOME/jueying_mapping_localization_ws/devel/setup.bash" && ' +
            overlay_source_snippet() +
            'exec /usr/bin/python -u "$@"',
            "_", str(script), "--local-session",
        ]
        if self.read_only:
            command.append("--read-only")
        channel = _LocalStreamChannel(command)
        with self._connection_lock:
            if not self.closed.is_set():
                self.channel = channel
                return
        channel.close()
        raise TransportError("本机 ROS 连接已取消")
