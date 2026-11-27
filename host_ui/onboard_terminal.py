"""Launch the original desktop UI through a local SSH forward to the robot."""
from __future__ import annotations

import argparse
import json
import logging
import os
from pathlib import Path
import select
import socketserver
import sys
import threading
import time
from http.client import RemoteDisconnected
from urllib.error import URLError

from paramiko import SSHException

ROOT = Path(__file__).resolve().parents[1]
for _entry in (str(ROOT / "lite2_sim" / "controllers" / "sensor_capture"), str(ROOT)):
    if _entry not in sys.path:
        sys.path.insert(0, _entry)

from host_ui import desktop


class ForwardServer(socketserver.ThreadingTCPServer):
    allow_reuse_address = True
    daemon_threads = True


def make_handler(transport, remote_port):
    class ForwardHandler(socketserver.BaseRequestHandler):
        def handle(self):
            channel = None
            try:
                channel = transport.open_channel("direct-tcpip", ("127.0.0.1", remote_port),
                                                 self.client_address, timeout=8)
                if channel is None:
                    return
                self.request.settimeout(3)
                channel.settimeout(3)
                while transport.is_active():
                    ready, _, _ = select.select([self.request, channel], [], [], 1.)
                    if self.request in ready:
                        data = self.request.recv(65536)
                        if not data:
                            return
                        channel.sendall(data)
                    if channel in ready:
                        data = channel.recv(65536)
                        if not data:
                            return
                        self.request.sendall(data)
            except (OSError, EOFError, SSHException):
                logging.getLogger(__name__).debug("机载终端转发连接结束", exc_info=True)
            finally:
                if channel is not None:
                    channel.close()

    return ForwardHandler


class OnboardForward:
    def __init__(self, local_port=8720, remote_port=8720):
        self.local_port = local_port
        self.remote_port = remote_port
        self.client = None
        self.server = None
        self.thread = None
        self.reused = False

    @property
    def url(self):
        return f"http://127.0.0.1:{self.local_port}"

    def start(self):
        # A root-owned forward may already be serving the same onboard runtime.
        try:
            desktop.TerminalBackend(self.url).start()
        except Exception:
            pass
        else:
            self.reused = True
            return
        sys.path.insert(0, str(ROOT / "navigation_benchmark"))
        from navigation_benchmark.p5_real_bag.p5_connection import connect

        if getattr(sys, 'frozen', False):
            from host_ui.app.paths import data_root
            from host_ui.app.config import Config
            config = Config.load(data_root(desktop=True) / 'host_ui/config.json')
            options = dict(config.get('link.options') or {})
            options.setdefault('host', desktop.DEFAULT_SSH_HOST)
            options.setdefault('username', desktop.DEFAULT_SSH_USER)
            self.client = connect(options)
        else:
            self.client = connect()
        transport = self.client.get_transport()
        transport.set_keepalive(3)
        try:
            self.server = ForwardServer(("127.0.0.1", self.local_port),
                                        make_handler(transport, self.remote_port))
            self.thread = threading.Thread(target=self.server.serve_forever,
                                           name="onboard-ui-forward", daemon=True)
            self.thread.start()
            backend = desktop.TerminalBackend(self.url)
            for attempt in range(3):
                try:
                    backend.start()
                    break
                except (RemoteDisconnected, ConnectionError, TimeoutError, URLError) as error:
                    if attempt == 2 or not transport.is_active():
                        raise RuntimeError(
                            f"SSH 转发后无法读取 Xavier 的 127.0.0.1:{self.remote_port}/api/health。"
                            "请检查机载 Web 任务服务和 SSH 转发日志。") from error
                    time.sleep(.5)
        except Exception:
            self.stop()
            raise

    def stop(self):
        if self.server is not None:
            if self.thread is not None and self.thread.is_alive():
                self.server.shutdown()
            self.server.server_close()
            self.server = None
        if self.thread is not None:
            self.thread.join(timeout=3)
            self.thread = None
        if self.client is not None:
            self.client.close()
            self.client = None


def main(argv=None):
    parser = argparse.ArgumentParser(description="Lite2 机载任务终端")
    parser.add_argument("--local-port", type=int, default=8720)
    parser.add_argument("--remote-port", type=int, default=8720)
    parser.add_argument("--browser", action="store_true", help="在 Edge 窗口中打开机载任务终端")
    parser.add_argument("--self-check", action="store_true")
    parser.add_argument("--smoke-test", action="store_true")
    parser.add_argument("--report")
    args = parser.parse_args(argv)
    if not getattr(sys, "frozen", False):
        os.environ["LITE2_HOST_UI_DATA_DIR"] = str(ROOT / "navigation_benchmark/results/p6_onboard/terminal_data")
    if not all(1 <= value <= 65535 for value in (args.local_port, args.remote_port)):
        parser.error("端口须为 1 至 65535")
    forward = OnboardForward(args.local_port, args.remote_port)
    try:
        forward.start()
        desktop_args = ["--backend-url", forward.url]
        if args.browser:
            desktop_args.append("--browser")
        if args.self_check:
            desktop_args.append("--self-check")
        if args.smoke_test:
            desktop_args.append("--smoke-test")
        if args.report:
            desktop_args.extend(("--report", args.report))
        return desktop.main(desktop_args)
    except Exception as error:
        root = desktop.configure_storage("onboard-terminal.log")
        logging.getLogger(__name__).exception("机载任务终端连接失败")
        if args.report:
            destination = Path(args.report)
            destination.parent.mkdir(parents=True, exist_ok=True)
            destination.write_text(json.dumps({"ok": False, "stage": "ssh_forward",
                                               "error": str(error)}, ensure_ascii=False, indent=2),
                                   encoding="utf-8")
        if not (args.self_check or args.smoke_test):
            desktop.ctypes.windll.user32.MessageBoxW(
                None, f"机载任务终端连接失败\n{error}\n\n日志目录\n{root / 'logs'}",
                "Lite2 机载任务终端", 0x10)
        return 1
    finally:
        forward.stop()


if __name__ == "__main__":
    raise SystemExit(main())

