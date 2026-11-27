# Build with host_ui/.venv-desktop/Scripts/python.exe -m PyInstaller --clean host_ui/packaging/Lite2HostUI.spec
from pathlib import Path

root = Path(SPECPATH).parent.parent
native_window = root / "build/lite2_terminal_window"
window_files = ["TerminalWindow.exe", "WebView2Loader.dll",
                "Microsoft.Web.WebView2.Core.dll", "Microsoft.Web.WebView2.WinForms.dll"]
if any(not (native_window / name).is_file() for name in window_files):
    raise SystemExit("Build the Windows terminal with host_ui/packaging/build_desktop.ps1 first.")
datas = [
    *((str(native_window / name), "terminal_window") for name in window_files),
    (str(root / "host_ui/web"), "host_ui/web"),
    (str(root / "host_ui/app/transports/ssh_ros_stream.py"), "host_ui/app/transports"),
    (str(root / "lite2_sim/hardware/navigation_mapping.launch"), "lite2_sim/hardware"),
    (str(root / "lite2_sim/controllers/sensor_capture/navigation_core"),
     "lite2_sim/controllers/sensor_capture/navigation_core"),
]
for relative in (
    "host_ui/app/server.py",
    "host_ui/app/node.py",
    "host_ui/app/config.py",
    "host_ui/app/paths.py",
    "host_ui/app/build_identity.py",
    "host_ui/app/map_identity.py",
    "host_ui/app/nav.py",
    "host_ui/app/explore.py",
    "host_ui/app/navigation_shadow.py",
    "host_ui/app/recorder.py",
    "host_ui/app/transports/ssh_ros.py",
    "host_ui/app/transports/ssh_ros_stream.py",
    "host_ui/app/transports/base.py",
    "host_ui/web/index.html",
    "host_ui/web/app.js",
    "host_ui/web/style.css",
    "lite2_sim/hardware/navigation_mapping.launch",
    "lite2_sim/hardware/lite2_live.py",
):
    datas.append((str(root / relative), str(Path(relative).parent)))
a = Analysis(
    [str(root / "host_ui/unified_desktop.py")],
    pathex=[str(root), str(root / "lite2_sim/controllers/sensor_capture")], datas=datas,
    hiddenimports=["navigation_core", "navigation_core.pure_pursuit", "numpy",
                   "navigation_core.sim_frontier_port", "navigation_core.planner",
                   "navigation_core.frontier_clusters", "navigation_core.exploration_grid",
                   "navigation_core.unified_frontier", "navigation_core.exploration_adapters",
                   "uvicorn.logging", "uvicorn.loops.asyncio",
                   "uvicorn.protocols.http.h11_impl", "uvicorn.protocols.websockets.websockets_impl",
                   "websockets.sync.client", "webview.platforms.winforms",
                   "webview.platforms.edgechromium", "win32timezone",
                   "host_ui.app.transports.ssh_ros", "host_ui.app.transports.vendor_udp",
                   "host_ui.app.transports.mock", "host_ui.app.transports.ros1"],
    excludes=["PyQt5", "PyQt6", "PySide2", "PySide6", "gi", "gtk", "pandas",
              "matplotlib", "tkinter", "pytest", "IPython"],
    noarchive=False,
)
pyz = PYZ(a.pure)
exe = EXE(pyz, a.scripts, [], name="Lite2HostUI", console=False,
          exclude_binaries=True, debug=False, strip=False, upx=False)
coll = COLLECT(exe, a.binaries, a.datas, strip=False, upx=False, name="Lite2HostUI")

