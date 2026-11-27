"""Windows desktop entry point for the Lite2 host application."""
from __future__ import annotations

import argparse
import ctypes
from ctypes import wintypes
import hashlib
import json
import logging
from logging.handlers import RotatingFileHandler
import os
from pathlib import Path
import socket
import sys
import threading
import time
from urllib.error import HTTPError, URLError
from urllib.parse import parse_qs, urlencode, urlsplit, urlunsplit
from urllib.request import Request, urlopen

if not getattr(sys, "frozen", False):
    _root = Path(__file__).resolve().parents[1]
    for _entry in (str(_root / "lite2_sim" / "controllers" / "sensor_capture"), str(_root)):
        if _entry not in sys.path:
            sys.path.insert(0, _entry)

TITLE = "Lite2 机器狗上位机"
LOGGER = logging.getLogger("host_ui.desktop")
DEFAULT_SSH_HOST = "192.168.1.103"
DEFAULT_SSH_USER = "ysc"


class SingleInstance:
    def __init__(self, name="Local\\Lite2HostUI.Desktop", title=TITLE):
        self.title = title
        self.kernel = ctypes.WinDLL("kernel32", use_last_error=True)
        self.kernel.CreateMutexW.argtypes = [ctypes.c_void_p, wintypes.BOOL, wintypes.LPCWSTR]
        self.kernel.CreateMutexW.restype = wintypes.HANDLE
        self.kernel.CloseHandle.argtypes = [wintypes.HANDLE]
        self.handle = self.kernel.CreateMutexW(None, False, name)
        if not self.handle:
            raise ctypes.WinError(ctypes.get_last_error())
        self.already_running = ctypes.get_last_error() == 183

    def focus_existing(self):
        user = ctypes.WinDLL("user32", use_last_error=True)
        user.FindWindowW.argtypes = [wintypes.LPCWSTR, wintypes.LPCWSTR]
        user.FindWindowW.restype = wintypes.HWND
        user.ShowWindow.argtypes = [wintypes.HWND, ctypes.c_int]
        user.SetForegroundWindow.argtypes = [wintypes.HWND]
        # A second click can arrive before the first instance creates its window.
        for _ in range(60):
            window = user.FindWindowW(None, self.title)
            if window:
                user.ShowWindow(window, 9)
                user.SetForegroundWindow(window)
                return
            time.sleep(0.1)

    def close(self):
        if self.handle:
            self.kernel.CloseHandle(self.handle)
            self.handle = None


def configure_storage(log_filename="desktop.log"):
    from host_ui.app.paths import data_root

    root = data_root(desktop=True)
    os.environ["LITE2_HOST_UI_DATA_DIR"] = str(root)
    log_dir = root / "logs"
    try:
        log_dir.mkdir(parents=True, exist_ok=True)
        handler = RotatingFileHandler(log_dir / log_filename, maxBytes=2 * 1024 * 1024,
                                      backupCount=3, encoding='utf-8')
    except OSError:
        import tempfile
        log_dir = Path(tempfile.mkdtemp(prefix='Lite2HostUI-log-'))
        handler = logging.FileHandler(log_dir / log_filename, encoding='utf-8')
    handler.setFormatter(logging.Formatter("%(asctime)s %(levelname)s %(name)s %(message)s"))
    logging.basicConfig(level=logging.INFO, handlers=[handler], force=True)
    return root


def _seed_desktop_link(config):
    """Empty mock configs are desktop first-run leftovers; prefer real-robot SSH."""
    kind = str(config.get("link.kind") or "mock").strip().lower()
    options = config.get("link.options") or {}
    if kind == "mock" and not options:
        config.update({
            "link": {
                "kind": "ssh_ros",
                "options": {
                    "host": DEFAULT_SSH_HOST,
                    "username": DEFAULT_SSH_USER,
                    "source_ip": "",
                    "read_only": False,
                },
            }
        })
        return True
    return False


def load_config(root):
    from host_ui.app.config import Config
    from host_ui.app.paths import resource_root

    target = root / "host_ui/config.json"
    if not target.exists():
        seed = resource_root() / "host_ui/config.json"
        config = Config.load(seed if seed.exists() else None)
        config.path = target
    else:
        config = Config.load(target)
    # The native application owns a loopback service. Robot connection is explicit
    # unless ssh_ros credentials are already available (see maybe_auto_connect).
    config.update({"web": {"host": "127.0.0.1", "port": 8710}})
    if _seed_desktop_link(config):
        LOGGER.info("桌面配置已从 mock 种子化为 ssh_ros（%s@%s）",
                    DEFAULT_SSH_USER, DEFAULT_SSH_HOST)
    config.save()
    return config


def _post_json(url, payload, timeout=5):
    body = json.dumps(payload).encode("utf-8")
    request = Request(url, data=body, headers={"Content-Type": "application/json"},
                      method="POST")
    with urlopen(request, timeout=timeout) as response:
        return json.load(response)


class DesktopApi:
    def __init__(self):
        self._identity = None
        self._backend = None

    @staticmethod
    def _target(host, username):
        identity = hashlib.sha256(f"{username}@{host}".encode("utf-8")).hexdigest()
        return f"Lite2HostUI/SSH/{identity}"

    def _sync_password_to_server(self, password):
        """Push password into the process that actually owns /api/link (may be external)."""
        if self._backend is None:
            return {"ok": True}
        try:
            result = _post_json(
                f"http://127.0.0.1:{self._backend.port}/api/credentials/ssh",
                {"password": password or ""},
            )
            if not result.get("ok"):
                return {"ok": False,
                        "message": result.get("message") or "服务进程拒绝写入 SSH 密码"}
            return {"ok": True}
        except (HTTPError, URLError, TimeoutError, OSError, ValueError) as error:
            LOGGER.exception("同步 SSH 密码到服务进程失败")
            return {"ok": False, "message": f"无法同步 SSH 密码到服务进程：{error}"}

    def restore_password(self, host, username):
        import win32cred
        import pywintypes

        self._identity = (host, username)
        try:
            credential = win32cred.CredRead(self._target(host, username),
                                           win32cred.CRED_TYPE_GENERIC)
        except pywintypes.error as error:
            if error.winerror == 1168:
                return False
            raise
        value = credential["CredentialBlob"]
        os.environ["HOST_UI_SSH_PASSWORD"] = (value.decode("utf-16-le")
                                               if isinstance(value, bytes) else value)
        return True

    def set_ssh_password(self, password, remember=False, host="", username=""):
        try:
            import win32cred
            import pywintypes

            if not isinstance(password, str) or len(password) > 1024:
                return {"ok": False, "message": "SSH 密码长度无效"}
            if not password:
                if self._identity != (host, username):
                    os.environ.pop("HOST_UI_SSH_PASSWORD", None)
                self.restore_password(host, username)
                synced = self._sync_password_to_server(
                    os.environ.get("HOST_UI_SSH_PASSWORD", ""))
                return synced if not synced.get("ok") else {"ok": True}
            os.environ["HOST_UI_SSH_PASSWORD"] = password
            self._identity = (host, username)
            target = self._target(host, username)
            if remember:
                win32cred.CredWrite({
                    "Type": win32cred.CRED_TYPE_GENERIC, "TargetName": target,
                    "UserName": username, "CredentialBlob": password.encode("utf-16-le"),
                    "Persist": win32cred.CRED_PERSIST_LOCAL_MACHINE,
                }, 0)
            else:
                try:
                    win32cred.CredDelete(target, win32cred.CRED_TYPE_GENERIC)
                except pywintypes.error as error:
                    if error.winerror != 1168:
                        raise
            synced = self._sync_password_to_server(password)
            if not synced.get("ok"):
                return synced
            return {"ok": True}
        except Exception:
            LOGGER.exception("保存 SSH 登录凭据失败")
            return {"ok": False, "message": "无法保存登录凭据，请查看桌面程序日志"}


class Backend:
    def __init__(self, config, port=8710):
        self.config = config
        self.port = port
        self.server = None
        self.thread = None
        self.listener = None
        self.app = None
        self.external = False

    def _attach_existing(self):
        """Reuse only a leftover backend that matches this tree's source stamp."""
        from host_ui.app.build_identity import source_fingerprint
        from host_ui.app.node import HOST_UI_VERSION

        try:
            base = f"http://127.0.0.1:{self.port}"
            with urlopen(base + "/api/status", timeout=2) as response:
                state = json.load(response)
            with urlopen(base + "/api/config", timeout=2) as response:
                saved = json.load(response)
            local_identity = source_fingerprint()
            remote_identity = state.get("build_identity")
            version_ok = state.get("version") == HOST_UI_VERSION
            identity_ok = bool(remote_identity) and remote_identity == local_identity
            shape_ok = ("safety" in state and "operator" in state
                        and isinstance(saved.get("kinds"), list))
            if not (version_ok and identity_ok and shape_ok):
                LOGGER.warning(
                    "拒绝复用 8710 旧后台：version=%r (want %r) build_identity=%r (want %r)",
                    state.get("version"), HOST_UI_VERSION,
                    remote_identity, local_identity)
                self._stale_backend = True
                return False
            # Keep the desktop-owned link preference (e.g. ssh_ros). Do not let a
            # leftover mock/offline server rewrite the on-disk desktop config.
            self.external = True
            self._stale_backend = False
            LOGGER.info("复用 8710 端口上的已有上位机服务（build_identity=%s）",
                        local_identity)
            return True
        except Exception:
            LOGGER.debug("现有端口未识别为上位机服务", exc_info=True)
            return False

    def start(self):
        import uvicorn
        from host_ui.app.server import create_app

        self._stale_backend = False
        self.listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        if hasattr(socket, "SO_EXCLUSIVEADDRUSE"):
            self.listener.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
        try:
            self.listener.bind(("127.0.0.1", self.port))
            self.listener.listen(128)
        except OSError as error:
            self.listener.close()
            self.listener = None
            if self._attach_existing():
                return
            if getattr(self, "_stale_backend", False):
                raise RuntimeError(
                    "8710 端口上的上位机后台源码与当前程序不一致（多为关闭窗口后遗留的旧进程）。"
                    "请先结束占用 8710 的 Python/上位机进程，再重新打开桌面程序。"
                ) from error
            raise RuntimeError("8710 端口已被占用，请退出之前的上位机服务后重新打开程序。") from error
        self.port = self.listener.getsockname()[1]
        self.config.update({"web": {"port": self.port}})
        self.app = create_app(self.config, auto_connect=False)
        settings = uvicorn.Config(self.app, host="127.0.0.1", port=self.port,
                                  log_config=None, access_log=False, loop="asyncio",
                                  http="h11", ws="websockets", lifespan="on",
                                  timeout_graceful_shutdown=2)
        self.server = uvicorn.Server(settings)
        self.thread = threading.Thread(target=self.server.run,
                                       kwargs={"sockets": [self.listener]},
                                       name="host-ui-server", daemon=True)
        self.thread.start()
        deadline = time.monotonic() + 20
        while time.monotonic() < deadline:
            if self.server.started:
                return
            if not self.thread.is_alive():
                break
            time.sleep(0.05)
        self.stop()
        raise RuntimeError("上位机服务启动失败，请查看日志目录中的 desktop.log。")

    @property
    def url(self):
        token = self.config.get("web.token")
        suffix = "?" + urlencode({"token": token}) if token else ""
        return f"http://127.0.0.1:{self.port}/{suffix}"

    def stop(self):
        if self.external:
            return
        if self.app is not None and hasattr(self.app.state, "node"):
            node = self.app.state.node
            try:
                node.stop_all("关闭桌面程序，停车并结束会话")
                node.config.save()
            except Exception:
                LOGGER.exception("保存关闭状态失败，将继续关闭服务")
        if self.server is not None:
            self.server.should_exit = True
        if self.thread is not None and self.thread.is_alive():
            self.thread.join(timeout=8)
        if self.listener is not None:
            self.listener.close()
            self.listener = None
        if self.thread is not None and self.thread.is_alive():
            LOGGER.error("后台服务退出超时")


class TerminalBackend:
    """Display the onboard service without constructing a Windows control loop."""

    window_title = TITLE + " · 机载任务终端"

    def __init__(self, url):
        parsed = urlsplit(str(url).strip())
        if (parsed.scheme not in ("http", "https") or not parsed.hostname
                or parsed.username or parsed.password or parsed.fragment
                or parsed.path not in ("", "/")):
            raise ValueError("机载服务地址须为 HTTP/HTTPS 根地址，可附带 token 参数")
        query = parse_qs(parsed.query, keep_blank_values=True)
        if set(query) - {"token"} or len(query.get("token", [])) > 1:
            raise ValueError("机载服务地址仅支持单个 token 查询参数")
        self.base_url = urlunsplit((parsed.scheme, parsed.netloc, "", "", ""))
        self.url = self.base_url + "/" + ("?" + parsed.query if parsed.query else "")
        self.token = (query.get("token") or [""])[0]
        self.health = None

    def get_json(self, path):
        headers = {"X-Auth-Token": self.token} if self.token else {}
        request = Request(self.base_url + path, headers=headers)
        with urlopen(request, timeout=8) as response:
            return json.load(response)

    def start(self):
        self.health = self.get_json("/api/health")
        if (self.health.get("runtime") or {}).get("location") != "onboard":
            raise RuntimeError("目标服务未声明机载运行位置，请核对机载服务地址")

    def stop(self):
        # The browser WebSocket owns the operator lease. Its disconnect is handled onboard.
        pass


class TerminalApi:
    def runtime_location(self):
        return "onboard"


def _start_system_browser(command, **kwargs):
    import subprocess

    bundled_dir = getattr(sys, "_MEIPASS", None)
    if bundled_dir is None:
        return subprocess.Popen(command, **kwargs)

    # PyInstaller puts its private DLLs ahead of Windows' normal search path.
    # Edge needs the system search path when it starts its renderer.
    kernel = ctypes.WinDLL("kernel32", use_last_error=True)
    set_dll_directory = kernel.SetDllDirectoryW
    set_dll_directory.argtypes = [wintypes.LPCWSTR]
    set_dll_directory.restype = wintypes.BOOL
    if not set_dll_directory(None):
        raise ctypes.WinError(ctypes.get_last_error())
    try:
        env = os.environ.copy()
        bundle = Path(bundled_dir).resolve()
        env["PATH"] = os.pathsep.join(
            entry for entry in env.get("PATH", "").split(os.pathsep)
            if entry and not Path(entry.strip('"')).resolve().is_relative_to(bundle)
        )
        return subprocess.Popen(command, env=env, **kwargs)
    finally:
        set_dll_directory(bundled_dir)


def run_edge_terminal(backend, smoke):
    """Show the same bundled web UI in an isolated browser window."""
    import subprocess
    import tempfile
    from websockets.sync.client import connect

    edge = next((Path(base) / "Microsoft/Edge/Application/msedge.exe"
                 for key in ("ProgramFiles(x86)", "ProgramFiles", "LOCALAPPDATA")
                 if (base := os.environ.get(key)) and
                 (Path(base) / "Microsoft/Edge/Application/msedge.exe").is_file()), None)
    if edge is None:
        raise RuntimeError("未找到 Microsoft Edge")
    with tempfile.TemporaryDirectory(prefix="Lite2-terminal-",
                                     ignore_cleanup_errors=True) as profile:
        profile_arg = f"--user-data-dir={profile}"
        if smoke:
            with tempfile.TemporaryFile() as output:
                command = [str(edge), "--headless=new", "--disable-gpu",
                    "--disable-extensions", "--disable-background-networking",
                    "--no-proxy-server", profile_arg,
                    "--virtual-time-budget=2000", "--dump-dom", backend.url]
                with _start_system_browser(command, stdout=output,
                                           stderr=subprocess.DEVNULL) as browser:
                    try:
                        exit_code = browser.wait(timeout=20)
                    except subprocess.TimeoutExpired:
                        browser.kill()
                        raise
                    if exit_code:
                        raise RuntimeError(f"Edge 页面检查退出，错误码 {exit_code}")
                output.seek(0)
                html = output.read().decode("utf-8", errors="replace")
            with urlopen(backend.base_url + "/static/app.js", timeout=8) as response:
                app_js = response.read().decode("utf-8", errors="replace")
            if 'id="map-canvas"' not in html or "Lite2 机器狗" not in html or "api/tasks" not in app_js:
                raise RuntimeError("原版地图界面或机载任务接口脚本缺失")
            address = urlsplit(backend.url)
            ws_scheme = "wss" if address.scheme == "https" else "ws"
            ws_url = urlunsplit((ws_scheme, address.netloc, "/ws", address.query, ""))
            with connect(ws_url, origin=backend.base_url,
                         proxy=None, open_timeout=5) as connection:
                hello = json.loads(connection.recv(timeout=5))
                if hello.get("type") != "hello":
                    raise RuntimeError("机载 WebSocket 未返回 hello")
                state = json.loads(connection.recv(timeout=5))
                if (state.get("type") != "state" or
                        (state.get("data") or {}).get("runtime", {}).get("location") != "onboard"):
                    raise RuntimeError("机载 WebSocket 未返回机载任务状态")
            return {"ok": True, "browser_dom": True, "map_canvas": True, "task_client": True,
                    "websocket": True, "runtime": "onboard"}
        process = _start_system_browser([str(edge), "--app=" + backend.url,
            profile_arg, "--no-first-run",
            "--disable-background-mode", "--no-proxy-server"])
        return {"ok": process.wait() == 0, "browser_window_started": True}


def run_native_terminal(backend, smoke):
    import subprocess
    import tempfile
    from host_ui.app.paths import resource_root

    helper = resource_root() / "terminal_window/TerminalWindow.exe"
    if not getattr(sys, "frozen", False):
        helper = resource_root() / "build/lite2_terminal_window/TerminalWindow.exe"
        if not helper.is_file():
            return run_edge_terminal(backend, smoke)
    with tempfile.TemporaryDirectory(prefix="Lite2-terminal-", ignore_cleanup_errors=True) as directory:
        folder = Path(directory)
        error_log = folder / "webview-error.log"
        with _start_system_browser([str(helper), backend.url, str(folder / "profile"),
                                    str(error_log), "smoke" if smoke else "window"]) as process:
            try:
                exit_code = process.wait(timeout=25 if smoke else None)
            except subprocess.TimeoutExpired:
                process.kill()
                raise
        if exit_code or error_log.exists():
            detail = error_log.read_text(encoding="utf-8-sig") if error_log.exists() else f"退出码 {exit_code}"
            raise RuntimeError(f"机载窗口启动失败：{detail}")
        return {"ok": True, "browser_window_started": True,
                **({"browser_dom": True, "map_canvas": True, "websocket": True,
                    "runtime": "onboard"} if smoke else {})}


def run_terminal(args, root):
    backend = TerminalBackend(args.backend_url)
    instance = None
    try:
        backend.start()
        if args.self_check:
            return {"ok": True, "runtime": backend.health["runtime"],
                    "windows_navigation_process": False,
                    "task_service": backend.get_json("/api/tasks")}
        if not args.smoke_test:
            identity = hashlib.sha256(backend.base_url.encode("utf-8")).hexdigest()[:16]
            instance = SingleInstance("Local\\Lite2HostUI.Terminal." + identity,
                                      backend.window_title)
            if instance.already_running:
                instance.focus_existing()
                return {"ok": True, "focused_existing": True}
        if args.browser:
            return run_edge_terminal(backend, args.smoke_test)
        return run_native_terminal(backend, args.smoke_test)
    finally:
        backend.stop()
        if instance is not None:
            instance.close()


def maybe_auto_connect(backend, api):
    """When ssh_ros is configured and a password is available, connect like run.py."""
    kind = str(backend.config.get("link.kind") or "").strip().lower()
    if kind != "ssh_ros":
        return
    password = os.environ.get("HOST_UI_SSH_PASSWORD") or ""
    if not password:
        LOGGER.info("已配置 ssh_ros，但尚无 SSH 密码，等待界面连接")
        return
    synced = api._sync_password_to_server(password)
    if not synced.get("ok"):
        LOGGER.warning("自动连接前同步密码失败：%s", synced.get("message"))
        return
    options = dict(backend.config.get("link.options") or {})
    try:
        result = _post_json(
            f"http://127.0.0.1:{backend.port}/api/link",
            {"kind": "ssh_ros", "options": options},
            timeout=30,
        )
    except HTTPError as error:
        detail = error.read().decode("utf-8", errors="replace") if error.fp else str(error)
        if error.code == 409:
            LOGGER.warning("自动连接被现有客户端会话阻止，密码已写入服务进程，"
                           "请在界面点击连接：%s", detail)
            return
        LOGGER.warning("自动连接失败（HTTP %s）：%s", error.code, detail)
        return
    except (URLError, TimeoutError, OSError, ValueError) as error:
        LOGGER.warning("自动连接失败：%s", error)
        return
    if result.get("ok"):
        LOGGER.info("已自动连接机载 ROS · SSH：%s", result.get("message"))
    else:
        LOGGER.warning("自动连接未成功：%s", result.get("message"))


def self_check(backend):
    from host_ui.app.paths import resource_root
    from websockets.sync.client import connect
    from navigation_core.unified_frontier import UnifiedFrontier
    from navigation_core.exploration_grid import ExplorationGrid
    import numpy as np

    # Software-only bundled-core check: no SDK, robot connection or controls.
    probe = ExplorationGrid(3, 3, 0.1, (0.0, 0.0, 0.0), np.full((3, 3), 100))
    shared_probe = UnifiedFrontier().step(probe, (0.15, 0.15, 0.0), 0.0)
    assert shared_probe["status"] == "start_blocked" and shared_probe["goal"] is None

    base = f"http://127.0.0.1:{backend.port}"
    with urlopen(base, timeout=5) as response:
        assert response.status == 200 and b"map-canvas" in response.read()
    with urlopen(base + "/static/app.js", timeout=5) as response:
        assert response.status == 200
    resources = resource_root()
    for name in ("host_ui/app/transports/ssh_ros_stream.py",
                 "lite2_sim/hardware/navigation_mapping.launch"):
        assert (resources / name).is_file(), name
    with connect(f"ws://127.0.0.1:{backend.port}/ws", open_timeout=5) as connection:
        for _ in range(100):
            message = json.loads(connection.recv(timeout=5))
            if message.get("type") == "hello":
                assert message["data"]["client_id"] == 1
                kinds = message["data"]["kinds"]
                assert any(k["kind"] == "ssh_ros" and k["available"] for k in kinds)
                break
        else:
            raise RuntimeError("WebSocket 初始化失败")
        connection.send(json.dumps({"type": "stop", "id": "desktop-check"}))
        for _ in range(100):
            message = json.loads(connection.recv(timeout=5))
            if message.get("id") == "desktop-check":
                assert message["ok"]
                break
        else:
            raise RuntimeError("停车指令回执缺失")
    return {"ok": True, "http": True, "websocket": True, "ssh_resources": True,
            "shared_frontier_core": True, "build_identity": backend.app.state.node.build_identity,
            "robot_connected": backend.app.state.node.link_up()}


def run_window(backend, api, root, smoke=False):
    import webview

    webview.settings["ALLOW_DOWNLOADS"] = True
    window = webview.create_window(getattr(backend, "window_title", TITLE), backend.url,
                                   js_api=api, width=1440, height=940,
                                   min_size=(1050, 700), background_color="#101820")
    result = {}

    def check_window():
        try:
            deadline = time.monotonic() + 30
            while time.monotonic() < deadline:
                ready = window.evaluate_js("!!(window.__ui && window.__ui.state.connected "
                                           "&& window.__ui.state.hello "
                                           "&& window.pywebview && window.pywebview.api)")
                if ready:
                    result.update(ok=True, native_window=True, live_data=True,
                                  title=window.evaluate_js("document.title"))
                    return
                time.sleep(0.25)
            result.update(ok=False, error="原生窗口未完成初始化")
        except Exception as error:
            result.update(ok=False, error=str(error))
        finally:
            window.destroy()

    webview.start(check_window if smoke else None, gui="edgechromium",
                  private_mode=False, storage_path=str(root / "browser"))
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=TITLE)
    parser.add_argument("--self-check", action="store_true", help=argparse.SUPPRESS)
    parser.add_argument("--smoke-test", action="store_true", help=argparse.SUPPRESS)
    parser.add_argument("--report", help=argparse.SUPPRESS)
    parser.add_argument("--backend-url", help="机载导航服务地址，仅启动原 UI 任务终端")
    parser.add_argument("--browser", action="store_true", help="在 Edge 窗口中打开机载任务终端")
    args = parser.parse_args(argv)
    instance = None
    backend = None
    report = {}
    root = configure_storage("onboard-terminal.log") if args.backend_url else configure_storage()
    try:
        if args.backend_url:
            report = run_terminal(args, root)
            return 0 if report.get("ok", not args.smoke_test) else 1
        if not (args.self_check or args.smoke_test):
            instance = SingleInstance()
            if instance.already_running:
                instance.focus_existing()
                return 0
        config = load_config(root)
        api = DesktopApi()
        if not (args.self_check or args.smoke_test):
            try:
                api.restore_password(str(config.get("link.options.host", DEFAULT_SSH_HOST)),
                                     str(config.get("link.options.username", DEFAULT_SSH_USER)))
            except Exception:
                LOGGER.warning("读取已保存密码失败，请在连接时输入密码", exc_info=True)
        backend = Backend(config, port=0 if args.self_check or args.smoke_test else 8710)
        backend.start()
        api._backend = backend
        if not (args.self_check or args.smoke_test):
            maybe_auto_connect(backend, api)
        if args.self_check:
            report = self_check(backend)
        else:
            report = run_window(backend, api, root, smoke=args.smoke_test)
        return 0 if report.get("ok", not args.smoke_test) else 1
    except Exception as error:
        LOGGER.exception("桌面程序运行失败")
        report = {"ok": False, "error": str(error)}
        if not (args.self_check or args.smoke_test):
            ctypes.windll.user32.MessageBoxW(None, f"{error}\n\n日志目录\n{root / 'logs'}",
                                            TITLE, 0x10)
        return 1
    finally:
        try:
            if backend is not None:
                backend.stop()
        finally:
            if instance is not None:
                instance.close()
            if args.report:
                destination = Path(args.report)
                destination.parent.mkdir(parents=True, exist_ok=True)
                destination.write_text(json.dumps(report, ensure_ascii=False, indent=2),
                                       encoding="utf-8")


if __name__ == "__main__":
    raise SystemExit(main())
