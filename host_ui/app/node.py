"""上位机节点：把传输层、安全闸门、导航、地图与录制串起来。

``HostNode`` 不依赖 FastAPI，可被单元测试直接驱动（手动调用 ``tick``）。
Web 服务在 asyncio 里以 25 Hz 调 :meth:`HostNode.tick`，以 20 Hz 调
:meth:`HostNode.snapshot` 广播；传输层回调从自己的线程进入，内部加锁。
"""
from __future__ import annotations

import json
import hashlib
import math
import threading
import time
import uuid
import copy
from pathlib import Path
from typing import Any

from .config import Config
from .explore import ExplorationPlanner, create_exploration_planner
from .exploration_completion import CompletionEvidence
from .nav import PointNavigator
from .exploration_control import ExplorationControl
from .mapping_control import MappingControl
from .paths import data_root, resolve_path
from .operator_lease import OperatorLease
from .posture_control import PostureControl
from .recording_control import RecordingControl, TickRecordContext
from .safety_gate import SafetyGate
from .telemetry import Telemetry
from .recorder import Recorder
from .state import EventLog, RateMeter, SafetyCore, TrailTracker, transform_pose
from .transports import (KINDS, NullTransport, Transport, TransportCallbacks,
                         available_kinds, create_transport)
from .transports.base import TransportError
from .build_identity import source_fingerprint
from .types import Frame, GridMap, wrap_deg

REPO_ROOT = data_root()
HOST_UI_VERSION = "1.4.1"


def _resolve_path(value: str | Path | None) -> Path | None:
    """相对路径按仓库根目录解析，避免受启动目录影响。"""
    return resolve_path(value, REPO_ROOT)


def _bearing_label(degrees: float) -> str:
    """Human label for a body-relative bearing (0° ahead, positive = left)."""
    value = float(degrees)
    if abs(value) <= 22.5:
        return "前方"
    if abs(value) <= 67.5:
        return "左前" if value > 0 else "右前"
    if abs(value) <= 112.5:
        return "左侧" if value > 0 else "右侧"
    if abs(value) <= 157.5:
        return "左后" if value > 0 else "右后"
    return "后方"


EXPLORATION_PLAN_PENDING = object()


class HostNode:
    """一个上位机实例（单机单机器人）。"""

    complete_exploration_on_map_closure = True

    def __init__(self, config: Config) -> None:
        self.config = config
        self._lock = threading.RLock()
        self._connection_lock = threading.RLock()
        self.started_at = time.monotonic()
        self._last_control_tick_time = None
        self.safety = SafetyCore(config.get("limits"), config.get("safety"), config.get("nav"))
        self.nav = PointNavigator(self._navigation_config(), config.get("limits"))
        from navigation_core import pure_pursuit as pursuit_module
        self.navigation_source_identity = {
            "controller": "pure_pursuit",
            "shared_core_sha256": hashlib.sha256(
                Path(pursuit_module.__file__).read_bytes()).hexdigest(),
            "host_adapter_sha256": hashlib.sha256(Path(__file__).with_name("nav.py").read_bytes()).hexdigest(),
            "model_sha256": None,
        }
        self.events = EventLog()
        self.recorder = Recorder(_resolve_path(config.get("record.dir")))
        self.control_rate = RateMeter()
        self.broadcast_rate = RateMeter()
        self.frame_rate = RateMeter()

        self.frame: Frame | None = None
        self.frame_count = 0
        self.last_frame_wall = 0.0
        # 地图、预编码缓存与建图线程（Phase 1 起由 MappingControl 持有）
        self._mapping = MappingControl(self)
        self.scan: list[tuple[float, float]] = []
        self.scan_stamp = 0.0
        self.trail = TrailTracker()
        self.link_kind = str(config.get("link.kind", "mock"))
        self.link_options: dict = dict(config.get("link.options") or {})
        self.link_started_at = 0.0
        self.link_error = ""
        self.clients = 0
        self._last_nav_state = "idle"
        # Nav2 速度出口：适配器由 OnboardNode 在 execute 模式按配置创建；
        # 这里只持有引用与诊断状态。
        self.nav2_source = None
        self._nav2_stale = False
        self._nav2_last_active = False
        self._nav_message_time = 0.0
        self._last_mode: int | None = None
        self._takeover_reported = False
        self._state_missing_reported = False
        # 录制启停与 tick 行（Phase 1 起由 RecordingControl 持有）
        self._recording = RecordingControl(self)
        # 遥测快照（Phase 1 起由 Telemetry 持有）
        self._telemetry = Telemetry(self)
        self._closed = False
        self._boot_message = ""
        # 操作权 / 操作者心跳（Phase 1 起由 OperatorLease 持有，HostNode 保留同名属性）
        self._operator = OperatorLease(self)
        # 姿态切换状态机（Phase 1 起由 PostureControl 持有，HostNode 保留同名属性）
        self._posture = PostureControl(self)
        # 使能/解除/急停与恢复取消（Phase 1 起由 SafetyGate 持有）
        self._safety_gate = SafetyGate(self)
        self.version = HOST_UI_VERSION
        self.build_identity = source_fingerprint()
        self.robot_version = ""
        # 自主探索（前沿探索建图）：只负责选目标，速度仍由 nav + SafetyCore 下发
        explore_cfg = self._explorer_config(self.config)
        self.explorer = create_exploration_planner(explore_cfg)
        # 探索状态容器（Phase 1 起由 ExplorationControl 持有；tick 编排仍在 Host）
        self._exploration_ctl = ExplorationControl(self)
        self._exploration_preview: list[list[float]] = []
        self._exploration_preview_time = 0.0
        self.navigation_shadow: dict = {}
        self._shadow_lock = threading.Lock()
        self._exploration_goal: tuple[float, float] | None = None
        self._exploration_failures = 0
        self._exploration_retry_at = 0.0
        self._exploration_observe_until = 0.0
        self._exploration_fault_since: float | None = None
        self._exploration_wait_started: float | None = None
        self._exploration_wait_signature = None
        self._exploration_wait_message = ""
        self._completion_evidence = CompletionEvidence()
        self._exploration_last_arrival_pose = None
        self._exploration_no_progress_arrivals = 0
        self._start_clearance_revision = None
        self._start_clearance_attempts = 0
        self._start_escape: dict | None = None
        self._start_escape_attempts = 0

        callbacks = TransportCallbacks(
            on_frame=self._on_frame,
            on_event=self._on_event,
            on_map=self._on_map,
            on_scan=self._on_scan,
        )
        self._transport_token = None
        self._callbacks = callbacks
        self.transport: Transport = NullTransport(None, callbacks)
        # v4：先把 limits（含加速度）推给执行传输，再允许 arm/发速度。
        self._refresh_motion_config()

        self.add_event("info", "host_start",
                       f"上位机启动，链路={self.link_kind}，配置={config.path or '默认'}")
        if config.warnings:
            for warning in config.warnings:
                self.add_event("warn", "config_normalized", warning)
        self._load_initial_map()
        if config.get("record.enabled"):
            self.start_recording(prefix="auto")

    # ------------------------------------------------------------------ 事件与回调
    def add_event(self, level: str, code: str, message: str, **detail: Any) -> None:
        event = self.events.add(level, code, message, **detail)
        if self.recorder.active:
            self.recorder.write_event(event)

    def _on_event(self, level: str, code: str, message: str) -> None:
        self.add_event(level, code, message)

    @staticmethod
    def _explorer_config(config):
        explore_cfg = dict(config.get("explore") or {})
        # 膨胀半径与导航保持一致（配置只维护 nav.inflate_m 一份）
        explore_cfg.setdefault("inflate_m", (config.get("nav") or {}).get("inflate_m", 0.30))
        if (explore_cfg.get("shared_core_enabled", False) or
                explore_cfg.get("exploration_controller") == "sim_ported"):
            explore_cfg["inflate_m"] = config.get("nav.inflate_m", 0.45)
            explore_cfg["arrival_tolerance_m"] = config.get("nav.tolerance_m", 0.30)
        # 未知区可通行语义跟随 nav 唯一开关，三候选（legacy/shared/sim_ported）
        # 的选点与规划据此统一；未接线前 legacy 选点与 nav 规划语义分裂。
        explore_cfg["allow_unknown"] = bool(config.get("nav.allow_unknown", False))
        return explore_cfg

    def _navigation_config(self) -> dict:
        nav = dict(self.config.get("nav") or {})
        nav["shared_exploration_core_enabled"] = bool(self.config.get("explore.shared_core_enabled", True))
        nav["exploration_controller"] = self.config.get("explore.exploration_controller", "legacy")
        nav["start_inflate_m"] = float(self.config.get("explore.start_inflate_m", 0.0) or 0.0)
        nav["start_exit_m"] = float(self.config.get("explore.start_exit_m", 0.0) or 0.0)
        return nav

    def _on_frame(self, frame: Frame) -> None:
        now = time.monotonic()
        with self._lock:
            self.frame = frame
            self.frame_count += 1
            self.last_frame_wall = time.time()
            self._state_missing_reported = False
            localized = self.map_pose()
            if localized is not None:
                self.trail.update(localized[0], localized[1])
            if self._last_mode is not None and frame.basic != self._last_mode:
                self.add_event("info", "mode_change",
                               f"机器人模式 basic: {self._last_mode} -> {frame.basic}",
                               basic=frame.basic)
            self._last_mode = frame.basic
            # 厂商遥控接管只报一次
            threshold = float(self.config.get("safety.joystick_threshold", 0.03))
            if frame.joystick_active(threshold):
                if not self._takeover_reported:
                    self._takeover_reported = True
                    self.add_event("warn", "joystick_takeover",
                                   "检测到厂商遥控器接管，运动指令已被拦截",
                                   joystick=list(frame.joystick))
            else:
                self._takeover_reported = False
        self.frame_rate.tick(now)

    def _on_map(self, grid: GridMap) -> None:
        self._mapping_control().on_map(grid)

    def _on_scan(self, points: list[tuple[float, float]]) -> None:
        with self._lock:
            self.scan = points[:2000]
            self.scan_stamp = time.monotonic()

    def _connection_callbacks(self, token):
        def guarded(callback):
            def deliver(*args):
                with self._lock:
                    if self._transport_token is token:
                        callback(*args)
            return deliver

        return TransportCallbacks(
            on_frame=guarded(self._on_frame),
            on_event=guarded(self._on_event),
            on_map=guarded(self._on_map),
            on_scan=guarded(self._on_scan),
        )

    @property
    def workspace_root(self) -> Path:
        """工作区根目录；运行期读取模块级 ``REPO_ROOT``，测试可据此重定向。"""
        return REPO_ROOT

    # ------------------------------------------------------------------ 地图
    # Phase 1：地图状态、预编码缓存与建图线程归 MappingControl；HostNode 保留
    # 同名可读写属性与门面方法，server / runtime / tick / exploration / 测试的
    # 调用点零改动。
    def _mapping_control(self) -> MappingControl:
        mapping = getattr(self, "_mapping", None)
        if mapping is None:
            mapping = MappingControl(self)
            self._mapping = mapping
        return mapping

    @property
    def map(self) -> GridMap | None:
        return self._mapping_control().grid

    @map.setter
    def map(self, value: GridMap | None) -> None:
        self._mapping_control().grid = value

    @property
    def map_revision(self) -> int:
        return self._mapping_control().revision

    @map_revision.setter
    def map_revision(self, value: int) -> None:
        self._mapping_control().revision = value

    @property
    def _map_session(self) -> int:
        return self._mapping_control().session

    @_map_session.setter
    def _map_session(self, value: int) -> None:
        self._mapping_control().session = value

    @property
    def _map_payload_cache(self) -> dict | None:
        return self._mapping_control().payload_cache

    @_map_payload_cache.setter
    def _map_payload_cache(self, value: dict | None) -> None:
        self._mapping_control().payload_cache = value

    @property
    def _map_message_json(self) -> str | None:
        return self._mapping_control().message_text

    @_map_message_json.setter
    def _map_message_json(self, value: str | None) -> None:
        self._mapping_control().message_text = value

    @property
    def _map_cache_revision(self) -> int:
        return self._mapping_control().cache_revision

    @_map_cache_revision.setter
    def _map_cache_revision(self, value: int) -> None:
        self._mapping_control().cache_revision = value

    @property
    def _mapping_thread(self) -> threading.Thread | None:
        return self._mapping_control().thread

    @_mapping_thread.setter
    def _mapping_thread(self, value: threading.Thread | None) -> None:
        self._mapping_control().thread = value

    @property
    def _mapping_request(self) -> dict:
        return self._mapping_control().request

    @_mapping_request.setter
    def _mapping_request(self, value: dict) -> None:
        self._mapping_control().request = value

    @property
    def _saved_map(self):
        return self._mapping_control().saved

    @_saved_map.setter
    def _saved_map(self, value) -> None:
        self._mapping_control().saved = value

    def _load_initial_map(self) -> None:
        self._mapping_control().load_initial()

    def load_map(self, grid: GridMap, source: str = "手动导入") -> None:
        self._mapping_control().load(grid, source)

    def load_map_file(self, path: str) -> tuple[bool, str]:
        return self._mapping_control().load_file(path)

    def set_map_align(self, align: dict) -> None:
        self._mapping_control().set_align(align)

    def _refresh_map_cache(self) -> None:
        self._mapping_control().refresh_cache()

    def map_payload(self) -> dict | None:
        return self._mapping_control().payload()

    def map_message_json(self) -> str | None:
        return self._mapping_control().message_json()

    def map_describe(self) -> dict | None:
        return self._mapping_control().describe()

    # ------------------------------------------------------------------ 链路管理
    def connect(self, kind: str | None = None, options: dict | None = None) -> tuple[bool, str]:
        with self._connection_lock:
            return self._connect(kind, options)

    def _make_transport(self, kind, options, callbacks):
        return create_transport(kind, options, callbacks)

    def _connect(self, kind: str | None, options: dict | None) -> tuple[bool, str]:
        kind = str(kind or self.config.get("link.kind", "mock")).strip().lower()
        if kind == "vendor":
            kind = "udp"
        elif kind == "ros1":
            kind = "ros"
        merged_options = dict(self.config.get(f"link.options") or {})
        merged_options.update(options or {})
        # 重连参数由配置统一注入（传输层不认识 config 对象）
        reconnect = self.config.get("link.reconnect")
        if isinstance(reconnect, dict):
            merged_options.setdefault("reconnect", dict(reconnect))
        if self._closed:
            return False, "上位机已关闭"
        token = object()
        try:
            transport = self._make_transport(kind, merged_options, self._connection_callbacks(token))
        except Exception as error:
            self.link_error = str(error)
            self.add_event("error", "link_error", f"创建链路失败：{error}")
            return False, f"创建链路失败：{error}"

        self.disconnect(reason="切换链路", silent=True)
        with self._lock:
            self._transport_token = token
        try:
            transport.start()
        except TransportError as error:
            with self._lock:
                self._transport_token = None
                self.frame = None
                self.scan = []
                self.scan_stamp = 0.0
            self.link_error = str(error)
            self.add_event("error", "link_error", f"{kind} 连接失败：{error}")
            try:
                transport.stop()
            except Exception:
                pass
            return False, f"连接失败：{error}"
        except Exception as error:
            with self._lock:
                self._transport_token = None
                self.frame = None
                self.scan = []
                self.scan_stamp = 0.0
            self.link_error = str(error)
            self.add_event("error", "link_error", f"{kind} 连接异常：{error}")
            try:
                transport.stop()
            except Exception:
                pass
            return False, f"连接异常：{error}"

        with self._lock:
            self.transport = transport
            self.link_kind = kind
            self.link_options = merged_options
            self.link_started_at = time.monotonic()
            self.link_error = ""
            self.trail.reset()
            if kind != "mock" and self.map is not None and self.map.name == "demo_lab":
                self.map = None
                self.map_revision += 1
        self.config.update({"link": {"kind": kind, "options": merged_options}})
        # 新传输对象需要立即收到当前 limits，否则 arm 后首帧会用默认加速度。
        self._refresh_motion_config()
        self.add_event("info", "link_up", f"已连接链路：{transport.label}")
        return True, f"已连接 {transport.label}"

    def disconnect(self, reason: str = "手动断开", silent: bool = False) -> None:
        with self._connection_lock:
            self._disconnect(reason, silent)

    def _disconnect(self, reason: str, silent: bool) -> None:
        with self._lock:
            self._transport_token = None
            transport = self.transport
            self.transport = NullTransport(None, self._callbacks)
            self.frame = None
            self.scan = []
            self.scan_stamp = 0.0
        self._posture_cancel.set()
        self.safety.end_posture()
        self.release_operator()
        self.stop_all(f"链路断开：{reason}")
        try:
            transport.stop()
        except Exception as error:
            self.add_event("error", "link_stop_failed", f"停止旧链路失败：{error}")
        if transport.kind != "offline":
            if not silent:
                self.add_event("info", "link_down", f"链路已断开：{reason}")

    def link_up(self) -> bool:
        try:
            status = self.transport.status()
        except Exception:
            return False
        return bool(status.get("connected"))

    # ------------------------------------------------------------------ 操作权 / 操作者心跳
    # Phase 1：租约状态与心跳归 OperatorLease；HostNode 保留读写同义属性，
    # runtime.py / server.py / 测试的调用点零改动。
    def _operator_lease(self) -> OperatorLease:
        """Lazily create the lease for tests that build the node via __new__."""
        lease = getattr(self, "_operator", None)
        if lease is None:
            lease = OperatorLease(self)
            self._operator = lease
        return lease

    @property
    def operator_id(self) -> int | None:
        return self._operator_lease().id

    @operator_id.setter
    def operator_id(self, value: int | None) -> None:
        self._operator_lease().id = value

    @property
    def operator_since(self) -> float | None:
        return self._operator_lease().since

    @operator_since.setter
    def operator_since(self, value: float | None) -> None:
        self._operator_lease().since = value

    @property
    def last_operator_activity(self) -> float:
        return self._operator_lease().last_activity

    @last_operator_activity.setter
    def last_operator_activity(self, value: float) -> None:
        self._operator_lease().last_activity = value

    def set_operator(self, client_id: int | None) -> None:
        self._operator_lease().acquire(client_id)

    def release_operator(self, client_id: int | None = None) -> tuple[bool, str]:
        return self._operator_lease().release(client_id)

    def operator_snapshot(self) -> dict:
        return self._operator_lease().snapshot()

    def note_operator_activity(self) -> None:
        self._operator_lease().note_activity()

    def _capability(self, name: str) -> bool:
        try:
            return bool((getattr(self.transport, "capabilities", {}) or {}).get(name))
        except Exception:
            return False

    # ------------------------------------------------------------------ 使能 / 解除
    def _link_status(self) -> dict:
        try:
            return self.transport.status()
        except Exception:
            return {"connected": False}

    def _safety_gate_control(self) -> SafetyGate:
        gate = getattr(self, "_safety_gate", None)
        if gate is None:
            gate = SafetyGate(self)
            self._safety_gate = gate
        return gate

    @property
    def _estop_recovery_lock(self):
        return self._safety_gate_control().estop_recovery_lock

    @property
    def _estop_recovery_cancel(self):
        return self._safety_gate_control().estop_recovery_cancel

    def arm(self) -> tuple[bool, str]:
        return self._safety_gate_control().arm()

    def disarm(self) -> tuple[bool, str]:
        return self._safety_gate_control().disarm()

    # ------------------------------------------------------------------ 姿态切换（纳入安全核心）
    # Phase 1：状态机、取消事件与线程归 PostureControl；HostNode 保留同名门面与
    # property，server / OnboardNode / 测试的调用点零改动。
    @property
    def posture_state(self) -> dict:
        return self._posture.state

    @posture_state.setter
    def posture_state(self, value: dict) -> None:
        self._posture.state = value

    @property
    def _posture_cancel(self) -> threading.Event:
        return self._posture.cancel_event

    @property
    def _posture_thread(self) -> threading.Thread | None:
        return self._posture.thread

    @_posture_thread.setter
    def _posture_thread(self, value: threading.Thread | None) -> None:
        self._posture.thread = value

    @property
    def _posture_lock(self):
        return self._posture.lock

    def posture(self, action: str) -> tuple[bool, str]:
        return self._posture.request(action)

    def _run_posture(self, action: str) -> None:
        self._posture.run(action)

    def cancel_posture(self, reason: str = "操作者取消姿态切换") -> tuple[bool, str]:
        return self._posture.cancel(reason)

    # ------------------------------------------------------------------ 急停
    def engage_estop(self, reason: str = "手动急停") -> tuple[bool, str]:
        return self._safety_gate_control().engage_estop(reason)

    def reset_estop(self, hold_s: float | None = None,
                    recover_protection: bool = False) -> tuple[bool, str]:
        return self._safety_gate_control().reset_estop(hold_s, recover_protection)

    def set_teleop(self, linear: float, angular: float, deadman: bool) -> tuple[bool, str]:
        return self._safety_gate_control().teleop(linear, angular, deadman)

    def stop_all(self, reason: str = "操作者立即停车") -> tuple[bool, str]:
        self.safety.release_teleop()
        self.safety.clear_nav()
        if self.nav.state in ("following", "aligning"):
            self.nav.cancel(reason)
        if self.exploration_state.get("state") in ("active", "paused"):
            # Use the caller's reason: a software fault must not be reported as
            # an operator stop, or the field log blames the operator for it.
            message = reason + "，探索已取消"
            self._set_exploration("cancelled", message, time.monotonic())
            self._exploration_preview = []
            self.add_event("warn", "exploration_cancel", message)
        self.add_event("warn", "stop", reason)
        return True, "已发送零速指令"

    def clear_trail(self) -> None:
        with self._lock:
            self.trail.reset()
        self.add_event("info", "trail_clear", "轨迹已清除")

    def _refresh_motion_config(self):
        limits = self.config.get("limits")
        self.safety.update_config(limits, self.config.get("safety"), self.config.get("nav"))
        self.nav.update_config(self._navigation_config(), limits)
        # v4：加速度以 limits.* 为唯一来源。执行传输把该值随速度帧送到桥；
        # 其他传输不支持时保持原行为。
        setter = getattr(self.transport, "set_motion_limits", None)
        if callable(setter):
            setter(limits)

    def set_limits(self, patch: dict) -> tuple[bool, str]:
        if not isinstance(patch, dict):
            return False, "参数格式错误"
        allowed = {"max_forward_m_s", "max_reverse_m_s", "max_yaw_rad_s",
                   "max_accel_m_s2", "max_yaw_accel_rad_s2",
                   "teleop_linear_m_s", "teleop_angular_rad_s"}
        nav_fields = {"nav_max_speed_m_s": "max_speed_m_s", "nav_max_yaw_rad_s": "max_yaw_rad_s"}
        update = {
            "limits": {key: value for key, value in patch.items() if key in allowed},
            "nav": {nav_fields[key]: value for key, value in patch.items() if key in nav_fields},
        }
        if not any(update.values()):
            return False, "没有可更新的限幅字段"
        with getattr(self, "_mission_lock", self._lock):
            candidate = Config(self.config.to_dict(), path=self.config.path)
            warnings = candidate.update(update)
            if candidate.path:
                try:
                    candidate.save()
                except OSError as error:
                    return False, f"限幅保存失败：{error}"
            self.config.update(update)
            self._refresh_motion_config()
        message = "限幅已更新"
        if warnings:
            message += "（" + "；".join(warnings) + "）"
        self.add_event("info", "limits", message, limits=update["limits"], nav=update["nav"])
        return True, message

    # ------------------------------------------------------------------ 导航
    def _apply_execution_limits(self, status: dict) -> None:
        reported = (status.get("execution") or {}).get("limits") or {}
        current = self.config.get("limits")
        patch = {}
        for key in ("max_forward_m_s", "max_reverse_m_s", "max_yaw_rad_s"):
            value = reported.get(key)
            if isinstance(value, (int, float)) and math.isfinite(value) and value > 0:
                if value < current[key]:
                    patch[key] = value
        if patch:
            self.config.update({"limits": patch})
            self._refresh_motion_config()
            self.add_event("info", "execution_limits", "速度已按机载执行限幅同步", limits=patch)

    def set_mapping(self, running: bool) -> tuple[bool, str]:
        return self._mapping_control().set_mapping(running)

    def save_map(self) -> tuple[bool, str]:
        return self._mapping_control().save_map()

    def map_pose(self, link_status: dict | None = None) -> tuple[float, float, float] | None:
        if self.link_kind == "ssh_ros":
            status = link_status if link_status is not None else self.transport.status()
            localization = status.get("localization") or {}
            if not status.get("connected") or not localization.get("valid"):
                return None
            with self._lock:
                if self.map is None or str(localization.get("frame", "")).lstrip("/") != self.map.name.lstrip("/"):
                    return None
            try:
                pose = tuple(float(localization[key]) for key in ("x", "y", "yaw_deg"))
                return pose if all(math.isfinite(value) for value in pose) else None
            except (KeyError, TypeError, ValueError):
                return None
        with self._lock:
            if self.frame is None:
                return None
            align = self.config.get("map.align")
            return transform_pose(self.frame.position[0], self.frame.position[1],
                                  self.frame.yaw_deg, align)

    def _nav2_active(self) -> bool:
        """Nav2 速度出口是否接管本周期的速度建议（默认关闭）。"""
        return False

    def set_goal(self, x: float, y: float, yaw_deg: float | None = None) -> tuple[bool, str]:
        if self.safety.estop:
            return False, "急停锁存中，无法启动导航"
        if not self._navigation_map_ready():
            return False, "实时地图缺失或过期，请等待建图更新"
        pose = self.map_pose()
        if pose is None:
            return False, "地图定位不可用或过期，请先启动建图并等待定位"
        # 手动点选目标：探索转为暂停，避免和操作者抢目标
        if self.exploration_state.get("state") == "active":
            self._exploration_goal = None
            self._set_exploration("paused", "切换手动目标，探索暂停", time.monotonic())
            self.add_event("warn", "exploration_paused", "操作者点选新目标，自主探索已暂停")
        ok, message = self._submit_goal(float(x), float(y), yaw_deg, pose)
        if ok:
            self.note_operator_activity()
            # Nav2 模式下，同一目标也下发给容器内 Nav2（动作服务器）。
            # 此时任务刚被准入、尚未变成 running，不能复用 _nav2_active()。
            source = getattr(self, "nav2_source", None)
            if (source is not None and getattr(self, "motion_output_enabled", False)
                    and self.config.get("nav.motion_source") == "nav2"):
                source.discard_result()  # 新目标丢弃上一目标的残留结果
                if source.send_goal(float(x), float(y), yaw_deg):
                    message = "nav2:" + message
                else:
                    self.add_event("warn", "nav2_send_failed",
                                   "Nav2 目标下发失败（relay 未连接），仍按本机规划跟踪")
            # The planner may have moved the endpoint inside the arrival
            # tolerance; record what is actually being tracked.
            effective = self.nav.snapshot().goal
            self.add_event("info", "nav_start",
                           f"导航目标 ({x:.2f}, {y:.2f})：{message}",
                           effective_goal=effective)
        else:
            self.add_event("warn", "nav_error", f"导航规划失败：{message}",
                           goal_diagnosis=self.nav.last_goal_diagnosis,
                           start_diagnosis=self.nav.last_start_diagnosis)
        return ok, message

    def _submit_goal(self, x: float, y: float, yaw_deg: float | None,
                     pose: tuple[float, float, float] | None = None,
                     ) -> tuple[bool, str]:
        """规划并启动导航（不写事件），供手动导航与自主探索共用。"""
        if not self._navigation_map_ready():
            return False, "实时地图缺失或过期，请等待建图更新"
        if pose is None:
            pose = self.map_pose()
            if pose is None:
                return False, "地图定位不可用或过期，请先启动建图并等待定位"
        with self._lock:
            grid = self.map
        return self.nav.set_goal(float(x), float(y), yaw_deg, grid, pose,
                                 time.monotonic())

    def cancel_nav(self, message: str = "导航已取消") -> tuple[bool, str]:
        self.nav.cancel(message)
        self.safety.clear_nav()
        self.add_event("info", "nav_cancel", message)
        return True, message

    def plan_preview(self) -> list[list[float]]:
        """当前导航路径（给前端画线）。"""
        return [[round(px, 3), round(py, 3)] for px, py in self.nav.snapshot().path]

    # ------------------------------------------------------------------ 自主探索
    def _exploration_state_machine(self) -> ExplorationControl:
        control = getattr(self, "_exploration_ctl", None)
        if control is None:
            control = ExplorationControl(self)
            self._exploration_ctl = control
        return control

    @property
    def exploration_state(self) -> dict:
        return self._exploration_state_machine().state

    @exploration_state.setter
    def exploration_state(self, value: dict) -> None:
        self._exploration_state_machine().state = value

    def _set_exploration(self, state: str, message: str, now: float | None = None) -> None:
        self._exploration_state_machine().set_state(state, message, now)

    def _mapping_unavailable(self, status: dict | None = None) -> bool:
        """建图/定位是否不可用（只对声明了 mapping 能力的链路生效）。"""
        if not self._capability("mapping"):
            return False
        if status is None:
            try:
                status = self.transport.status()
            except Exception:
                return False
        mapping = status.get("mapping") or {}
        if str(mapping.get("state") or "") == "running":
            return False
        localization = status.get("localization") or {}
        if localization.get("valid"):
            return False
        return True

    def _navigation_map_ready(self, status: dict | None = None) -> bool:
        """实机导航必须使用新鲜的机载地图；导入的旧图仅用于查看。"""
        if self.link_kind != "ssh_ros":
            return True
        status = self._link_status() if status is None else status
        return bool((status.get("map_health") or {}).get("valid"))

    def exploration_snapshot(self) -> dict:
        return self._exploration_state_machine().snapshot()

    def evaluate_navigation_shadow(self) -> dict:
        """Compare planners on copied live inputs; never enter the execution chain."""
        from .navigation_shadow import evaluate_shadow
        if not self._shadow_lock.acquire(blocking=False):
            return {"ok": False, "message": "影子规划正在计算", "motion_output_enabled": False}
        try:
            with self._lock:
                grid = copy.deepcopy(self.map)
                frame = copy.deepcopy(self.frame)
                pose = self.map_pose()
                cfg = self.config.to_dict()
                revision = self.map_revision
                status = copy.deepcopy(self._link_status())
                execution = self._execution_summary(status)
                runtime = {
                    "link_up": self.link_up(),
                    "armed": execution.get("armed") is True,
                    "mode_confirmed": execution.get("mode_confirmed") is True,
                    "operator_alive": not self._operator_stale(time.monotonic()),
                    "estop": self.safety.estop,
                    "posture_action": self.posture_state.get("action")
                        if self.posture_state.get("state") == "pending" else None,
                    "localization_valid": pose is not None,
                    "map_valid": self._navigation_map_ready(status),
                }
            result = evaluate_shadow(grid, pose, cfg, frame, time.monotonic(), runtime_state=runtime)
            result["map_revision"] = revision
            result["source_stamp"] = None if grid is None else grid.source_stamp
            result["localization"] = status.get("localization", {})
            result["map_health"] = status.get("map_health", {})
            result["host_wall_s"] = time.time()
            result["ok"] = True
            self.navigation_shadow = result
            self.add_event("info", "navigation_shadow", "只读影子规划完成，未发送运动指令",
                           shadow=result)
            return result
        finally:
            self._shadow_lock.release()

    def start_exploration(self) -> tuple[bool, str]:
        """开始/继续自主探索：由前沿算法选目标，导航链路自动前往。"""
        return self._exploration_state_machine().start()

    def stop_exploration(self, reason: str = "操作者停止探索") -> tuple[bool, str]:
        return self._exploration_state_machine().stop(reason)

    def _emit_exploration_error(self, message: str) -> None:
        """前沿计算异常限频上报（1 次 / 5 s）。"""
        self._exploration_state_machine().emit_error(message)

    def _refresh_exploration_preview(self, now: float, force: bool = False) -> None:
        """前沿预览 1 Hz 刷新（避免每次 tick 都做全图扫描）。"""
        self._exploration_state_machine().refresh_preview(now, force)

    def _exploration_plan(self, grid, pose, now, shared=False):
        if shared:
            return self.explorer.step(grid, pose, now)
        xy = pose if self.config.get("explore.exploration_controller") == "sim_ported" else pose[:2]
        return self.explorer.next_goal(grid, xy, now)

    def _submit_exploration_goal(self, target, pose):
        return self._submit_goal(target[0], target[1], None, pose)

    def _defer_frontier_failure(self, goal, now):
        return False

    def _exploration_tick(self, now: float, pose: tuple[float, float, float] | None,
                          link_up: bool, status: dict) -> None:
        """探索状态机：安全检查 -> 目标结果处理 -> 选下一个前沿目标。"""
        state = self.exploration_state.get("state")
        if state not in ("active", "paused", "waiting_for_map_clearance"):
            return
        reason = ""
        transient = ""
        if self.safety.estop:
            reason = "急停锁存，探索已取消"
        elif self.safety.posture_active:
            reason = "姿态切换，探索已取消"
        elif not link_up:
            reason = "链路断开，探索已取消"
        elif pose is None:
            transient = "地图定位失效"
        elif self._operator_stale(now):
            reason = "操作者心跳超时，探索已取消"
        elif self._mapping_unavailable(status):
            reason = "建图已停止且定位无效，探索已取消"
        elif not self._navigation_map_ready(status):
            transient = "实时地图过期"
        if not reason and transient:
            # A single stale pose/map sample must not kill the mission: stop
            # motion at once, but keep the exploration through a short grace
            # window and only cancel if the fault persists.
            if self._exploration_fault_since is None:
                self._exploration_fault_since = now
                self.add_event("warn", "exploration_transient_fault",
                               transient + "（短暂，等待恢复）",
                               link_connected=status.get("connected"),
                               state_age_s=status.get("last_frame_age_s"),
                               localization=dict(status.get("localization") or {}),
                               map_health=dict(status.get("map_health") or {}))
            if now - self._exploration_fault_since < 1.0:
                self.nav.cancel(transient + "，导航暂停等待恢复")
                self.safety.clear_nav()
                self.exploration_state["message"] = transient + "，等待恢复"
                return
            reason = transient + "，探索已取消"
        elif not reason and self._exploration_fault_since is not None:
            self._exploration_fault_since = None
            self.add_event("info", "exploration_fault_recovered", "定位或地图输入恢复，探索继续")
        if reason:
            self._exploration_fault_since = None
            self.nav.cancel(reason)
            self.safety.clear_nav()
            self._set_exploration("cancelled", reason, now)
            self._exploration_preview = []
            self.add_event("warn", "exploration_cancel", reason,
                           link_connected=status.get("connected"),
                           state_age_s=status.get("last_frame_age_s"),
                           ssh_connected=status.get("ssh_connected"),
                           localization=dict(status.get("localization") or {}),
                           map_health=dict(status.get("map_health") or {}))
            return

        if state not in ("active", "waiting_for_map_clearance"):
            self._refresh_exploration_preview(now)
            return

        threshold = float(self.config.get("safety.joystick_threshold", 0.03))
        if self.frame is not None and self.frame.joystick_active(threshold):
            self.nav.cancel("物理遥控接管，探索暂停")
            self.safety.clear_nav()
            self._set_exploration("paused", "物理遥控接管，探索暂停；需手动继续", now)
            self.add_event("warn", "exploration_paused", "物理遥控接管，探索暂停")
            return

        if hasattr(self.explorer, "core"):
            self._shared_frontier_tick(now, pose)
            return

        pose_xy = (float(pose[0]), float(pose[1]))
        nav_state = self.nav.state
        goal = self._exploration_goal
        max_failures = int(self.config.get("explore.max_consecutive_failures", 3))

        if goal is not None and nav_state == "arrived":
            with self._lock:
                reached_map = self.map
            if reached_map is not None:
                self.explorer.mark_visited(goal[0], goal[1], reached_map)
            previous = self._exploration_last_arrival_pose
            min_progress = max(0.1, float(self.config.get("nav.tolerance_m", 0.15)))
            progressed = previous is None or math.dist(previous, pose_xy) >= min_progress
            with self._lock:
                if progressed:
                    self.exploration_state["goals_visited"] += 1
                visited = self.exploration_state["goals_visited"]
            if progressed:
                self._exploration_last_arrival_pose = pose_xy
                self._exploration_no_progress_arrivals = 0
            else:
                self._exploration_no_progress_arrivals += 1
            self._exploration_goal = None
            self._exploration_failures = 0
            self._exploration_observe_until = now + float(
                self.config.get("explore.observation_wait_s", 3.0))
            self._exploration_wait_started = None
            with self._lock:
                self.exploration_state["consecutive_failures"] = 0
            self.add_event("info", "exploration_goal",
                           f"探索目标已到达（第 {visited} 个）")
            if self._exploration_no_progress_arrivals >= 2:
                self.nav.cancel("连续前沿目标未产生实际位移")
                self.safety.clear_nav()
                self._exploration_retry_at = now + 3.0
                self.exploration_state["message"] = (
                    "连续前沿目标未产生实际位移；保持探索，等待新地图后重选")
                self.add_event("warn", "exploration_waiting",
                               self.exploration_state["message"])
                return
        elif goal is not None and nav_state in ("blocked", "stuck"):
            if self._defer_frontier_failure(goal, now):
                self._exploration_goal = None
                return
            self.explorer.blacklist(goal[0], goal[1], nav_state, now)
            self._exploration_goal = None
            self._exploration_failures += 1
            with self._lock:
                self.exploration_state["consecutive_failures"] = self._exploration_failures
                self.exploration_state["blacklisted"] = int(
                    self.explorer.stats().get("blacklisted") or 0)
            self.add_event("warn", "exploration_goal",
                           f"探索目标失败（{nav_state}），已拉黑该区域")
            if self._exploration_failures >= max_failures:
                message = (f"连续 {self._exploration_failures} 次探索目标失败；"
                           "保持探索，短暂等待后重选其他前沿")
                self._exploration_failures = 0
                self._exploration_retry_at = now + 5.0
                with self._lock:
                    self.exploration_state["consecutive_failures"] = 0
                self.exploration_state["message"] = message
                self.add_event("warn", "exploration_waiting", message)
        elif goal is not None and nav_state in ("cancelled", "idle"):
            # 目标被手动/安全原因取消，作废本次目标后重新选择
            self._exploration_goal = None

        if self._exploration_goal is None and self.nav.state not in ("following", "aligning"):
            if now < max(self._exploration_observe_until, self._exploration_retry_at):
                self.exploration_state["message"] = "已到达前沿，停车等待新观测"
                self._refresh_exploration_preview(now)
                return
            self._exploration_retry_at = now + 1.0
            with self._lock:
                grid = self.map
            if grid is None:
                self._set_exploration("failed", "地图不可用，探索中止", now)
                self.add_event("error", "exploration_failed", "地图不可用，探索中止")
                return
            try:
                target = self._exploration_plan(grid, pose, now)
                if target is EXPLORATION_PLAN_PENDING:
                    self._exploration_retry_at = now
                    return
            except Exception as error:  # 算法异常不能拖死控制环
                self._set_exploration("failed", f"前沿计算失败：{error}", now)
                self.add_event("error", "exploration_failed", f"前沿计算失败：{error}")
                return
            if target is None:
                stats = self.explorer.stats()
                why = stats.get("decision_reason", "no_candidates")
                signature = (self._map_session, grid.name, why)
                if self._exploration_wait_started is None or signature != self._exploration_wait_signature:
                    self._exploration_wait_started = now
                    self._exploration_wait_signature = signature
                elapsed = now - self._exploration_wait_started
                identity = (self._map_session, grid.name, grid.resolution, grid.origin[2])
                source_stamp = (getattr(grid, "source_stamp", None)
                                if self.link_kind == "ssh_ros" else self.map_revision)
                has_free_space = any(value < 50 for value in grid.data)
                open_edge = any(grid.is_free(x, y) for x, y in (
                    [(x, 0) for x in range(grid.width)]
                    + [(x, grid.height - 1) for x in range(grid.width)]
                    + [(0, y) for y in range(grid.height)]
                    + [(grid.width - 1, y) for y in range(grid.height)]))
                confirmed = (self._completion_evidence.observe(now, identity, source_stamp)
                             if why == "no_frontiers" and has_free_space and not open_edge else False)
                if why != "no_frontiers" or not has_free_space or open_edge:
                    self._completion_evidence.reset()
                if why == "no_frontiers" and confirmed and self.complete_exploration_on_map_closure:
                    message = "当前地图已无未知边界，探索完成"
                    self._set_exploration("completed", message, now)
                    self._exploration_preview = []
                    self.add_event("info", "exploration_complete", message)
                else:
                    messages = {
                        "start_blocked":
                            "机器人起点被占据或进入障碍膨胀区；停车等待地图清障",
                        "start_out_of_map":
                            "机器人定位在地图范围外；停车等待定位和地图更新",
                        "invalid_pose":
                            "定位无效；停车等待定位恢复",
                        "no_candidates":
                            "仍有未知边界，但当前没有安全候选；保持探索并等待地图更新",
                        "waiting_for_map":
                            "候选区域暂避中；保持探索并等待新地图或冷却结束",
                        "no_frontiers":
                            "当前无可达前沿；保持探索，继续确认地图边界",
                    }
                    message = messages.get(
                        why, "暂无可执行前沿；保持探索并等待地图更新")
                    planning_status = stats.get("planning_status")
                    if why == "start_blocked" and planning_status == "insufficient_observations":
                        message = "机器人起点尚未观测为空闲；停车等待地图更新"
                    elif why == "start_blocked" and planning_status == "start_out_of_map":
                        message = messages["start_out_of_map"]
                    self.exploration_state["message"] = message
                    if self._exploration_wait_message != message:
                        self._exploration_wait_message = message
                        self.add_event("info", "exploration_waiting", message,
                                       reason=why, planning_status=planning_status,
                                       elapsed_s=round(elapsed, 1))
                return
            self._exploration_wait_started = None
            self._exploration_wait_signature = None
            self._exploration_wait_message = ""
            self._completion_evidence.reset()
            ok, message = self._submit_exploration_goal(target, pose)
            if ok:
                self._exploration_goal = (float(target[0]), float(target[1]))
                with self._lock:
                    self.exploration_state["last_goal"] = [round(target[0], 3),
                                                           round(target[1], 3)]
                self.add_event("info", "exploration_goal",
                               f"探索目标 ({target[0]:.2f}, {target[1]:.2f})：{message}")
            else:
                if self._defer_frontier_failure(target, now):
                    return
                self.explorer.blacklist(target[0], target[1], "plan_failed", now)
                self._exploration_failures += 1
                with self._lock:
                    self.exploration_state["consecutive_failures"] = self._exploration_failures
                    self.exploration_state["blacklisted"] = int(
                        self.explorer.stats().get("blacklisted") or 0)
                if self._exploration_failures >= max_failures:
                    text = (f"连续 {self._exploration_failures} 次目标规划失败；"
                            f"保持探索并短暂等待：{message}")
                    self._exploration_failures = 0
                    self._exploration_retry_at = now + 5.0
                    with self._lock:
                        self.exploration_state["consecutive_failures"] = 0
                    self.exploration_state["message"] = text
                    self.add_event("warn", "exploration_waiting", text)
        self._refresh_exploration_preview(now)

    # ------------------------------------------------------------------ 录制
    def _recording_control(self) -> RecordingControl:
        recording = getattr(self, "_recording", None)
        if recording is None:
            recording = RecordingControl(self)
            self._recording = recording
        return recording

    @property
    def _last_recorded_nav_path_version(self):
        return self._recording_control().last_nav_path_version

    @_last_recorded_nav_path_version.setter
    def _last_recorded_nav_path_version(self, value) -> None:
        self._recording_control().last_nav_path_version = value

    @property
    def _last_row_time(self):
        return self._recording_control().last_row_time

    @_last_row_time.setter
    def _last_row_time(self, value) -> None:
        self._recording_control().last_row_time = value

    def start_recording(self, prefix: str = "session") -> tuple[bool, str]:
        return self._recording_control().start(prefix)

    def stop_recording(self) -> tuple[bool, str]:
        return self._recording_control().stop()

    # ------------------------------------------------------------------ 仿真调试
    def simulate(self, joystick: Any = None, link: Any = None) -> tuple[bool, str]:
        simulate = getattr(self.transport, "simulate", None)
        if not callable(simulate):
            return False, "当前链路不支持仿真调试"
        try:
            simulate(joystick=joystick, link=link)
        except Exception as error:
            return False, f"仿真注入失败：{error}"
        detail = []
        if joystick is not None:
            detail.append(f"遥控摇杆={joystick}")
        if link is not None:
            detail.append(f"链路={'恢复' if link else '断开'}")
        message = "仿真注入：" + "，".join(detail)
        self.add_event("warn", "simulate", message)
        return True, message

    def _operator_stale(self, now: float) -> bool:
        """操作者心跳超时（导航/自动运动的安全前提）。"""
        return self._operator_lease().stale(
            now,
            bool(self.config.get("safety.require_operator", True)),
            float(self.config.get("safety.nav_operator_timeout_s", 2.5)))

    # ------------------------------------------------------------------ 控制 tick
    def _shared_frontier_tick(self, now, pose):
        """Execution glue only; shared core owns selection and failure memory."""
        if self._start_escape is not None:
            self._tick_start_escape(now, pose)
            return
        waiting_clearance = self.exploration_state.get("state") == "waiting_for_map_clearance"
        with self._lock:
            grid = self.map
            map_revision = self.map_revision
        max_attempts = int(self.config.get("explore.start_clearance_max_attempts", 5))
        if waiting_clearance:
            changed = map_revision != self._start_clearance_revision
            retry_exhausted = self._start_clearance_attempts >= max_attempts
            continuous = not self.complete_exploration_on_map_closure
            if ((not changed or retry_exhausted) and now < self._exploration_retry_at
                    or (retry_exhausted and not continuous)):
                if retry_exhausted and not continuous:
                    self.exploration_state["message"] = (
                        "起点清障重试达到上限；保持停止，等待人工继续或处置")
                self.safety.clear_nav()
                self._refresh_exploration_preview(now)
                return
            if changed:
                self._start_clearance_revision = map_revision
            self._start_clearance_attempts = min(max_attempts, self._start_clearance_attempts + 1)
            self._exploration_retry_at = now + float(
                self.config.get("explore.start_clearance_retry_s", 1.0))
        elif now < self._exploration_retry_at:
            return
        else:
            self._exploration_retry_at = now + 0.5
        event = None
        if self._exploration_goal is not None:
            if self.nav.state == "arrived":
                event = "arrived"
                self.exploration_state["goals_visited"] += 1
                self._exploration_goal = None
                self._exploration_observe_until = now + float(self.config.get("explore.observation_wait_s", 3.0))
            elif self.nav.state in ("blocked", "stuck"):
                goal, self._exploration_goal = self._exploration_goal, None
                if self._defer_frontier_failure(goal, now):
                    return
                event = "failed" if self.nav.state == "blocked" else "stalled"
        if event is not None:
            # Consume transition once, before a stationary observation dwell.
            self.explorer.core.suppress(self.explorer.core.goal,
                "visited" if event == "arrived" else event, now, failed=event != "arrived")
            if event == "arrived":
                self.explorer.core.failures = 0
        if now < self._exploration_observe_until:
            self.exploration_state["message"] = "已到达前沿，停车等待新观测"
            return
        if (self._exploration_goal is not None and
                self.nav.state in ("following", "aligning")):
            # Finish the accepted route before selecting another frontier.
            # PointNavigator still checks updated map geometry every tick and
            # reports blocked/stuck, which triggers the failure branch above.
            return
        decision = self._exploration_plan(grid, pose, now, shared=True)
        if decision is EXPLORATION_PLAN_PENDING:
            self._exploration_retry_at = now
            return
        self.exploration_state.update(frontiers=int(decision.get("raw_frontiers", 0)),
                                      blacklisted=decision.get("suppressed", 0),
                                      shared_core=decision)
        target = decision.get("goal")
        if target is None:
            self.nav.cancel("共享探索：" + decision["reason"])
            self.safety.clear_nav()
            self._exploration_goal = None
            self.exploration_state["message"] = "共享探索：" + decision["reason"]
            if decision["status"] == "map_complete":
                if self.complete_exploration_on_map_closure:
                    self._set_exploration("completed", "共享探索：闭合已知地图经多次新地图确认")
                else:
                    self._set_exploration("active", "当前地图暂无可达前沿，停车等待新观测", now)
                    self._exploration_retry_at = now + 3.0
                return
            if decision["status"] == "start_blocked":
                self.nav.cancel("起点安全检查失败，等待地图清障")
                self.safety.clear_nav()
                self._start_clearance_revision = map_revision
                self._start_clearance_attempts = max(1, self._start_clearance_attempts)
                retry_s = float(self.config.get("explore.start_clearance_retry_s", 1.0))
                if (not self.complete_exploration_on_map_closure
                        and self._start_clearance_attempts >= max_attempts):
                    retry_s = max(retry_s, 3.)
                self._exploration_retry_at = now + retry_s
                escape = decision.get("start_escape") or {}
                diagnosis = decision.get("start_diagnosis") or {}
                sources = diagnosis.get("inflation_sources") or {}
                source_details = []
                for kind, label in (("occupied", "最近占用格"), ("unknown", "最近未知格")):
                    source = sources.get(kind)
                    if source is None:
                        continue
                    distance = source["grid_center_distance_m"]
                    description = "%s距起点格中心 %.2f m" % (label, distance)
                    if distance > 0:
                        x, y = source["center"]
                        bearing = math.degrees(math.atan2(y - pose[1], x - pose[0]))
                        description += "（机体方位 %+.0f°）" % wrap_deg(bearing - pose[2])
                    source_details.append(description)
                detail = "共享探索起点受阻（膨胀半径 %.2f m" % self.explorer.core.cfg["inflate_m"]
                if source_details:
                    detail += "，" + "、".join(source_details)
                detail += "），保持停止并等待地图证据"
                if escape:
                    detail += "。附近未膨胀格在机体方位 %+.0f°、%.1f m 处" % (
                        float(escape.get("relative_deg", 0.0)),
                        float(escape.get("distance_m", 0.0)))
                if waiting_clearance:
                    self.exploration_state["message"] = detail
                else:
                    self._set_exploration("waiting_for_map_clearance", detail, now)
                    self.add_event("warn", "shared_frontier_start_blocked", detail,
                                   diagnosis=diagnosis, start_escape=escape)
                    self._maybe_start_escape(now, pose, escape)
            elif waiting_clearance:
                self._set_exploration("active", "起点已通过安全检查，继续等待可达前沿", now)
                self._start_clearance_attempts = 0
                self._start_clearance_revision = None
            return
        if waiting_clearance:
            self._set_exploration("active", "地图清障已确认，恢复安全目标规划", now)
            self.add_event("info", "exploration_clearance_recovered",
                           "起点完整安全膨胀区已通过检查，恢复规划",
                           map_revision=map_revision,
                           attempts=self._start_clearance_attempts)
            self._start_clearance_attempts = 0
            self._start_clearance_revision = None
        selected = tuple(target)
        if selected != self._exploration_goal or self.nav.state not in ("following", "aligning"):
            if self._exploration_goal is not None:
                self.nav.cancel("共享核心切换目标")
                self.safety.clear_nav()
            ok, message = self._submit_exploration_goal(target, pose)
            if ok:
                self._exploration_goal = selected
                self.exploration_state["message"] = "共享核心探索目标已规划"
            else:
                self._exploration_goal = None
                if not self._defer_frontier_failure(selected, now):
                    self.explorer.core.suppress(selected, message, now)

    def _maybe_start_escape(self, now, pose, escape):
        """Drive autonomously to the nearest clear cell when the start is blocked.

        Safety-gated and bounded: onboard execute mode only, explicitly enabled,
        START running, operator present, no e-stop/posture, short straight move
        on the raw obstacle mask, at most three attempts.
        """
        if not bool(self.config.get("explore.start_escape_autonomy", False)):
            return
        if getattr(self, "runtime_location", "host") != "onboard":
            return
        if not getattr(self, "motion_output_enabled", False):
            return
        if self._start_escape is not None or pose is None or not escape:
            return
        if self._start_escape_attempts >= 3:
            if self._start_escape_attempts == 3:
                self._start_escape_attempts += 1
                self.add_event("warn", "start_escape_giveup",
                               "自主挪车已尝试 3 次仍无法开始探索；请手动遥控到空旷区域")
            return
        distance = float(escape.get("distance_m") or 0.0)
        if not 0.12 <= distance <= 1.5:
            return
        if self.safety.estop or self.safety.posture_active or self._operator_stale(now):
            return
        ledger = getattr(self, "ledger", None)
        if ledger is not None:
            task = ledger.task()
            if not task or task["kind"] != "START" or task["state"] != "running":
                return
        with self._lock:
            grid = self.map
        ok, message = self.nav.set_escape_goal(
            float(escape["x"]), float(escape["y"]), grid, pose, now)
        if not ok:
            self.add_event("warn", "start_escape_failed",
                           "自主挪车目标未获准：" + str(message))
            return
        self._start_escape = dict(target=(float(escape["x"]), float(escape["y"])),
                                  started=now, distance_m=distance)
        self.exploration_state["message"] = "起点受阻，自主挪向最近可行区（%.1f m）" % distance
        self.add_event("info", "start_escape_begin",
                       "起点受阻，自主挪向最近可行区：机体方位 %+.0f°（%s）、%.1f m" % (
                           float(escape.get("relative_deg", 0.0)),
                           _bearing_label(escape.get("relative_deg", 0.0)), distance),
                       target=list(self._start_escape["target"]))

    def _tick_start_escape(self, now, pose):
        escape = self._start_escape
        if (self.safety.estop or self.safety.posture_active or pose is None
                or self._operator_stale(now)):
            self.nav.cancel("自主挪车中止")
            self.safety.clear_nav()
            self._start_escape = None
            self.add_event("warn", "start_escape_aborted",
                           "自主挪车中止：安全前提不满足，请手动遥控")
            return
        if now - float(escape.get("started") or now) > 15.0:
            self.nav.cancel("自主挪车超时")
            self.safety.clear_nav()
            self._start_escape = None
            self.add_event("warn", "start_escape_failed", "自主挪车超时，请手动遥控挪车")
            return
        state = self.nav.state
        if state == "arrived":
            self._start_escape = None
            self._start_escape_attempts += 1
            self._start_clearance_revision = None
            self._exploration_retry_at = 0.0
            self.exploration_state["message"] = "已自主挪到最近可行区，重新核验起点"
            self.add_event("info", "start_escape_arrived", "已自主挪到最近可行区，重新核验起点")
        elif state in ("blocked", "stuck", "failed", "cancelled"):
            self._start_escape = None
            self.add_event("warn", "start_escape_failed",
                           "自主挪车未完成（%s），请手动遥控挪车" % state)

    def tick(self, now: float | None = None, *, status=None, hold_navigation=False) -> dict:
        tick_started_perf = time.perf_counter()
        now = time.monotonic() if now is None else now
        tick_interval = (None if self._last_control_tick_time is None
                         else now - self._last_control_tick_time)
        self._last_control_tick_time = now
        self.control_rate.tick(now)
        frame = self.frame
        if status is None:
            status = self._link_status()
        link_up = bool(status.get("connected"))
        obstacles = status.get("obstacles")
        if isinstance(obstacles, dict):
            self.nav.ingest_obstacles(obstacles, now)
        self._apply_execution_limits(status)
        session = ((status.get("control") or {}).get("control_session")
                   or (status.get("execution") or {}).get("control_session") or {})
        if link_up and session.get("paused_reason") == "estop" and not self.safety.estop:
            self.safety.engage_estop("机载急停仍锁存，请完成机载复位")

        # 导航更新（必须在安全闸门之前，让本周期指令进入 safety）
        nav2_source = getattr(self, "nav2_source", None)
        if nav2_source is not None:
            # 静默看门狗只在 Nav2 实际接管时计时，避免 idle 期重连风暴。
            nav2_source.set_active(self._nav2_active())
            # 任务被 stale 暂停后 poll() 不再执行；tick 主动重连（1 s 节流），
            # 保证 relay 重启/僵尸接管后连接最终恢复。
            nav2_source.ensure_connected()
        nav_active = self.nav.state in ("following", "aligning")
        navigation_requested = nav_active
        navigation_suggestion = None
        navigation_compute_s = None
        if nav_active and self.safety.posture_active:
            self.nav.cancel("姿态切换，导航取消")
            nav_active = False
        elif nav_active and not self.safety.estop and self._operator_stale(now):
            self.nav.cancel("操作者心跳超时，导航取消")
            nav_active = False
            self.add_event("warn", "nav_operator_timeout",
                           "超过操作者心跳时限，自主导航已取消并零速")
        pose = self.map_pose(status)
        if nav_active and hold_navigation:
            self.safety.clear_nav()
        elif nav_active and pose is None:
            self.nav.cancel("地图定位失效，导航取消")
            self.safety.clear_nav()
            nav_active = False
        if nav_active and not hold_navigation and not self._navigation_map_ready(status):
            self.nav.cancel("实时地图过期，导航取消")
            self.safety.clear_nav()
            nav_active = False
        # 自主探索状态机：先处理上一个目标的结果，再选下一个前沿目标
        self._exploration_tick(now, pose, link_up, status)
        nav_active = self.nav.state in ("following", "aligning")
        if nav_active and not hold_navigation and not self.safety.estop and pose is not None:
            with self._lock:
                grid = self.map
            speed_feedback = None
            feedback_age = status.get("last_frame_age_s")
            if (frame is not None and feedback_age is not None
                    and 0.0 <= float(feedback_age) <= float(self.config.get("safety.state_timeout_s", 1.5))
                    and math.isfinite(frame.velocity_body[0])):
                speed_feedback = frame.velocity_body[0]
            navigation_started = time.perf_counter()
            command = self.nav.update(now, pose, grid, linear_speed_m_s=speed_feedback)
            navigation_compute_s = time.perf_counter() - navigation_started
            if self._nav2_active() and getattr(self, "nav2_source", None) is not None:
                if not self._nav2_last_active:
                    self._nav2_last_active = True
                    self.add_event("info", "nav2_control_source",
                                   "速度建议来源切换为 nav2（SafetyCore/租约门禁不变）")
                # 状态机仍由 nav.update 驱动（到达/卡死判定照旧），但输出
                # 指令改用 Nav2 建议；过期时回零并交给 _fault 暂停任务。
                suggestion = self.nav2_source.poll()
                if suggestion is not None and suggestion.get("waiting"):
                    # 重连后首帧未到：回零但不判 stale，遥测也不记为
                    # "Nav2 建议=0"（navigation_suggestion 保持 None）。
                    self._nav2_stale = False
                    navigation_suggestion = None
                    self.safety.set_nav_command(0.0, 0.0, True)
                else:
                    self._nav2_stale = suggestion is None
                    if suggestion is not None:
                        navigation_suggestion = [float(suggestion["linear"]),
                                                 float(suggestion["angular"])]
                        self.safety.set_nav_command(navigation_suggestion[0],
                                                    navigation_suggestion[1], True)
                    else:
                        self.safety.set_nav_command(0.0, 0.0, False)
            elif command is not None:
                if self._nav2_last_active:
                    self._nav2_last_active = False
                    self.add_event("info", "nav2_control_source",
                                   "速度建议来源切换为 custom")
                navigation_suggestion = [float(command[0]), float(command[1])]
                self.safety.set_nav_command(command[0], command[1], True)
            else:
                if self._nav2_last_active:
                    self._nav2_last_active = False
                    self.add_event("info", "nav2_control_source",
                                   "速度建议来源切换为 custom（本拍无建议）")
                self.safety.set_nav_command(0.0, 0.0, False)
        elif not nav_active:
            if self._nav2_last_active:
                self._nav2_last_active = False
                self.add_event("info", "nav2_control_source",
                               "速度建议来源切换为 custom（导航结束）")
            self._nav2_stale = False
            self.safety.set_nav_command(0.0, 0.0, False)

        decision = self.safety.tick(now, frame, link_up)

        # 厂商遥控接管或急停时，导航任务一并取消，避免恢复后突然继续跑
        if decision.zero_reason in ("joystick_takeover", "estop") and \
                self.nav.state in ("following", "aligning"):
            self.nav.cancel("安全拦截，导航取消")
            self.safety.clear_nav()

        # 导航状态变化 -> 事件
        nav_state = self.nav.state
        if nav_state != self._last_nav_state:
            if nav_state == "arrived":
                self.add_event("info", "nav_arrived", "导航到达目标点")
            elif nav_state == "stuck":
                self.add_event("warn", "nav_stuck", "导航卡死，已中止")
            self._last_nav_state = nav_state

        # 持续输出（含零速），传输层内部还有一层零速看门狗
        send_started_perf = time.perf_counter()
        try:
            # Shutdown can occur while a planning tick is still finishing in
            # the control worker. Serialize its final send with the close flag.
            with self._lock:
                if not self._closed:
                    self.transport.send_velocity(decision.linear_m_s, decision.angular_rad_s)
        except Exception as error:
            self.add_event("error", "link_error", f"速度指令下发失败：{error}")

        cycle_timing = {
            "control_cycle_interval_s": tick_interval,
            "controller_compute_s": navigation_compute_s,
            "send_enqueue_s": time.perf_counter() - send_started_perf,
            "tick_compute_before_record_s": time.perf_counter() - tick_started_perf,
            "send_time_semantics": "host transport call; not onboard receive or one-way network delay",
        }
        self._record_navigation_tick(
            now, navigation_requested, pose, frame, status,
            navigation_suggestion, decision, cycle_timing)
        self._record_tick(now, decision, navigation_suggestion, pose=pose,
                          frame=frame, link_status=status,
                          cycle_timing=cycle_timing)
        return {"decision": decision, "nav": self.nav.snapshot().as_dict(),
                "link": status}

    def _record_navigation_tick(self, now: float, navigation_requested: bool,
                                pose: tuple[float, float, float] | None, frame,
                                link_status: dict, navigation_suggestion,
                                decision, cycle_timing=None) -> None:
        """Write low-volume, per-control-cycle diagnostics during navigation."""
        self._recording_control().record_navigation(TickRecordContext(
            now=now, decision=decision,
            navigation_suggestion=navigation_suggestion, pose=pose, frame=frame,
            link_status=link_status, cycle_timing=cycle_timing,
            navigation_requested=navigation_requested))

    def _record_tick(self, now: float, decision, navigation_suggestion=None,
                     pose: tuple[float, float, float] | None = None, frame=None,
                     link_status: dict | None = None, cycle_timing=None) -> None:
        self._recording_control().record_tick(TickRecordContext(
            now=now, decision=decision,
            navigation_suggestion=navigation_suggestion, pose=pose, frame=frame,
            link_status=link_status, cycle_timing=cycle_timing))

    # ------------------------------------------------------------------ 快照
    @staticmethod
    def _battery_percent(frame: Frame | None) -> float | None:
        """兼容厂商 0.00~1.00 与实测直接给百分数两种固件行为。"""
        if frame is None:
            return None
        raw = frame.raw or {}
        value = raw.get("battery_percent")
        if value is None:
            value = raw.get("battery_level_raw")
        if value is None:
            return None
        try:
            number = float(value)
        except (TypeError, ValueError):
            return None
        if not math.isfinite(number) or number < 0:
            return None
        return round(number if number > 1.5 else number * 100.0, 1)

    @staticmethod
    def _execution_summary(link: dict) -> dict:
        execution = (link or {}).get("execution") or {}
        inner = execution.get("control") or {}
        control = (link or {}).get("control") or {}
        armed = control.get("armed")
        if armed is None:
            armed = inner.get("armed")
        mode_confirmed = control.get("mode_confirmed")
        if mode_confirmed is None:
            mode_confirmed = inner.get("mode_confirmed")
        return {
            "armed": None if armed is None else bool(armed),
            "mode_confirmed": None if mode_confirmed is None else bool(mode_confirmed),
            "reason": execution.get("reason") or control.get("reason") or "",
            # Onboard bridge reports depth on the execution message; the host
            # control dict only exists for ssh_ros. Fall back so the console can
            # show the depth heartbeat in both modes.
            "depth_age_s": (control.get("depth_age_s")
                            if control.get("depth_age_s") is not None
                            else execution.get("depth_age_s")),
            "depth_fresh": (control.get("depth_fresh")
                            if control.get("depth_fresh") is not None
                            else execution.get("depth_fresh")),
            "pending": control.get("pending"),
            "last_error": control.get("last_error") or "",
        }

    def _telemetry_control(self) -> Telemetry:
        telemetry = getattr(self, "_telemetry", None)
        if telemetry is None:
            telemetry = Telemetry(self)
            self._telemetry = telemetry
        return telemetry

    def snapshot(self, now: float | None = None) -> dict:
        return self._telemetry_control().snapshot(now)

    def hello(self) -> dict:
        """WebSocket 建连时的完整初始化数据。"""
        return self._telemetry_control().hello()

    # ------------------------------------------------------------------ 关闭
    def shutdown(self) -> None:
        with self._lock:
            if self._closed:
                return
            self._closed = True
        self.safety.release_teleop()
        self.disconnect(reason="服务退出", silent=True)
        if self.recorder.active:
            self.recorder.stop()
