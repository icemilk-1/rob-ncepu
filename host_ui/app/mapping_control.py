"""地图载入、缓存与建图控制协作者。

Phase 1 Step 3 从 ``HostNode`` 抽出。对外语义保持不变：

* ``map`` / ``map_revision`` / ``_map_session`` / ``_mapping_thread`` /
  ``_mapping_request`` / ``_saved_map`` 以及预编码缓存仍是 HostNode 上的可读写
  属性，server、runtime、tick、exploration 与测试直接读写它们；
* ``set_mapping`` 遵守锁序不变式：锁内忙检查 → **锁外** ``stop_all`` → 锁内
  双检提交；不得把停车放回 ``_lock``；
* 地图缓存只在 revision 未被并发更新时写入，避免旧编码覆盖新图。

协作者不 import ``HostNode``，只使用注入 host 的 ``config`` / ``_lock`` /
``add_event`` / ``stop_all`` / ``cancel_nav`` / ``nav`` / ``trail`` /
``transport`` / ``_capability`` / ``_completion_evidence`` / ``version`` /
``link_kind`` / ``workspace_root``。
"""

from __future__ import annotations

import json
import math
import threading
import time
import uuid
from pathlib import Path

from .mapstore import demo_map, load_map_file as load_map_file_from_disk, save_map_bundle
from .paths import data_root, resolve_path
from .types import GridMap


class MappingControl:
    """地图状态、预编码缓存与建图线程。"""

    def __init__(self, host) -> None:
        self._host = host
        self.grid: GridMap | None = None
        self.revision = 0
        self.session = 0
        self._reset_confirmed_at: float | None = None
        self.payload_cache: dict | None = None
        self.message_text: str | None = None
        self.cache_revision = -1
        self.thread: threading.Thread | None = None
        self.request: dict = {}
        self.saved = None

    def _workspace_root(self) -> Path:
        """工作区根目录：优先取 host 上运行期解析的值，测试可重定向。"""
        root = getattr(self._host, "workspace_root", None)
        return Path(root) if root is not None else data_root()

    # ------------------------------------------------------------------ 输入
    def on_map(self, grid: GridMap) -> None:
        from .map_identity import attach_identity, is_significant_correction

        host = self._host
        with host._lock:
            if self._reset_confirmed_at is not None:
                received = getattr(grid, "received_monotonic_s", None)
                age = getattr(grid, "source_age_s", None)
                if (not all(isinstance(value, (int, float)) and math.isfinite(value)
                            for value in (received, age))
                        or age < 0 or received - age <= self._reset_confirmed_at):
                    return
            previous = self.grid
            identity = str(getattr(grid, "map_identity", "") or "") or "projected_map"
            attach_identity(grid, session_id=self.session,
                            content_revision=getattr(grid, "content_revision", 0),
                            map_identity=identity)
            corrected = is_significant_correction(previous, grid)
            announce = previous is None
            if previous is not None:
                announce = (
                    abs(previous.width - grid.width) >= 10
                    or abs(previous.height - grid.height) >= 10
                    or abs(previous.origin[0] - grid.origin[0]) >= .5
                    or abs(previous.origin[1] - grid.origin[1]) >= .5
                    or abs(previous.resolution - grid.resolution) > 1e-9
                    or (str(getattr(grid, "map_identity", "") or "")
                        and str(getattr(grid, "map_identity", ""))
                        != str(getattr(previous, "map_identity", "") or ""))
                )
            self.grid = grid
            self.revision += 1
            self._invalidate_cache_locked()
        self._refresh_cache_if_needed()
        if corrected and host.nav.state in ("following", "aligning"):
            replan = getattr(host, "_on_map_correction_replan", None)
            if callable(replan):
                replan("地图回环/重建校正，已停车等待重规划", grid)
            else:
                host.cancel_nav("地图回环/重建校正，已停车等待重规划")
                host.add_event("warn", "map_correction_replan",
                               f"地图身份变化：{getattr(grid, 'map_identity', '')} "
                               f"rev={getattr(grid, 'content_revision', 0)}")
        if announce:
            host.add_event("info", "map_loaded",
                           f"地图已加载：{grid.name} {grid.width}x{grid.height} "
                           f"@{grid.resolution}m/格 "
                           f"id={getattr(grid, 'map_identity', '') or '-'} "
                           f"rev={getattr(grid, 'content_revision', 0)}")

    def clear_live(self, confirmed_at: float) -> None:
        with self._host._lock:
            self._reset_confirmed_at = confirmed_at
            self.grid = None
            self.revision += 1
            self.session += 1
            self._invalidate_cache_locked()
            self._host._completion_evidence.reset()
        self._refresh_cache_if_needed()

    def load_initial(self) -> None:
        host = self._host
        path = host.config.get("map.file")
        if path:
            host.load_map_file(str(path))
            return
        if host.config.get("map.demo", True):
            try:
                grid = demo_map()
                with host._lock:
                    self.grid = grid
                    self.revision += 1
                    self._invalidate_cache_locked()
                self._refresh_cache_if_needed()
                host.add_event("info", "map_demo",
                               f"已加载示例地图 {grid.width}x{grid.height}")
            except Exception as error:  # 地图模块缺失时不影响启动
                host.add_event("warn", "map_unavailable", f"示例地图加载失败：{error}")

    def load(self, grid: GridMap, source: str = "手动导入") -> None:
        host = self._host
        host.stop_all()
        host._completion_evidence.reset()
        with host._lock:
            self.session += 1
            grid.session_id = self.session
            self.grid = grid
            self.revision += 1
            self._invalidate_cache_locked()
            host.trail.reset()
        self._refresh_cache_if_needed()
        host.add_event("info", "map_loaded",
                       f"{source}：{grid.name} {grid.width}x{grid.height} "
                       f"@{grid.resolution}m/格")

    def load_file(self, path: str) -> tuple[bool, str]:
        host = self._host
        target = resolve_path(path, self._workspace_root())
        try:
            grid = load_map_file_from_disk(str(target))
        except Exception as error:
            host.add_event("error", "map_error", f"地图加载失败：{error}")
            return False, str(error)
        self.load(grid, source=f"地图文件 {target.name}")
        return True, f"已加载地图 {grid.name}"

    def set_align(self, align: dict) -> None:
        host = self._host
        host.config.update({"map": {"align": align}})
        with host._lock:
            host.trail.reset()
        host.add_event("info", "map_align",
                       f"地图对齐已更新：x={align.get('x', 0):.2f} y={align.get('y', 0):.2f} "
                       f"yaw={align.get('yaw_deg', 0):.1f}°")

    # ------------------------------------------------------------------ 缓存
    def _invalidate_cache_locked(self) -> None:
        self.payload_cache = None
        self.message_text = None
        self.cache_revision = -1

    def _refresh_cache_if_needed(self) -> None:
        """仅当有活跃客户端连接时立即预编码；无人观看时惰性推迟到读取侧。"""
        if int(getattr(self._host, "clients", 0) or 0) > 0:
            self.refresh_cache()

    def refresh_cache(self) -> None:
        host = self._host
        with host._lock:
            grid = self.grid
            revision = self.revision
        payload = None
        message = None
        if grid is not None:
            payload = grid.to_payload()
            message = ('{"type":"map","data":'
                       + json.dumps(payload, ensure_ascii=False,
                                    separators=(",", ":")) + "}")
        with host._lock:
            if revision == self.revision:
                self.payload_cache = payload
                self.message_text = message
                self.cache_revision = revision

    def payload(self) -> dict | None:
        host = self._host
        with host._lock:
            if self.cache_revision == self.revision:
                return self.payload_cache
            if self.grid is None:
                return None
        self.refresh_cache()
        with host._lock:
            if self.cache_revision == self.revision:
                return self.payload_cache
            return self.grid.to_payload() if self.grid is not None else None

    def message_json(self) -> str | None:
        host = self._host
        with host._lock:
            if self.cache_revision == self.revision:
                return self.message_text
        self.refresh_cache()
        with host._lock:
            return self.message_text

    def describe(self) -> dict | None:
        host = self._host
        with host._lock:
            return self.grid.describe() if self.grid is not None else None

    # ------------------------------------------------------------------ 建图
    def set_mapping(self, running: bool) -> tuple[bool, str]:
        host = self._host
        if not host._capability("mapping"):
            return False, "当前链路不支持机载建图控制"
        with host._lock:
            if self.thread is not None and self.thread.is_alive():
                return False, "建图操作正在执行"
            transport = host.transport
        # stop_all 在 OnboardNode 里会取 _mission_lock，而 tick 的锁序是
        # _mission_lock → _lock。持 _lock 调用 stop_all 会形成 ABBA 死锁，
        # 因此先释放 _lock 停车，再重新取锁提交（锁外窗口用双检兜底）。
        host.stop_all()
        with host._lock:
            if self.thread is not None and self.thread.is_alive():
                return False, "建图操作正在执行"
            host._completion_evidence.reset()
            if running:
                self.session += 1
            self.request = {"state": "starting" if running else "stopping",
                            "message": "正在启动建图" if running else "正在停止建图"}

            def run():
                try:
                    ok, message = transport.set_mapping(running)
                except Exception as error:
                    ok, message = False, str(error)
                with host._lock:
                    self.request = {} if ok else {"state": "failed", "message": message}
                host.add_event("info" if ok else "error", "mapping", message)

            self.thread = threading.Thread(target=run, name="mapping-control", daemon=True)
            self.thread.start()
        return True, "建图请求已提交"

    def save_map(self) -> tuple[bool, str]:
        host = self._host
        with host._lock:
            if self.grid is None:
                return False, "没有地图可以保存"
            grid = self.grid.copy()
            provenance = {
                "source_stamp": getattr(self.grid, "source_stamp", None),
                "map_session": getattr(self.grid, "session_id", self.session),
                "source_frame": self.grid.name,
                "map_revision": self.revision,
                "host_ui_version": host.version,
                "link_kind": host.link_kind,
            }
        directory = self._workspace_root() / "host_ui/maps" / (time.strftime("mapped_%Y%m%d_%H%M%S")
                                                   + "_" + uuid.uuid4().hex[:6])
        try:
            target = save_map_bundle(grid, directory, provenance)
        except (OSError, ValueError, TypeError) as error:
            message = f"地图保存失败：{error}"
            host.add_event("error", "map_save_failed", message)
            return False, message
        self.saved = str(target)
        host.add_event("info", "map_saved", f"地图已保存：{target}")
        return True, str(target)
